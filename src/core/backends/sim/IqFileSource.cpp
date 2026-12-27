#include "core/backends/sim/IqFileSource.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace AetherSDR {

namespace {
constexpr double kTwoPi = 6.283185307179586;
}

bool IqFileSource::open(const QString& cf32Path, int requiredRateHz, QString* error, double dbmAtFullScale)
{
    if (!m_reader.open(cf32Path, error))
        return false;
    const int takeRate = int(m_reader.sampleRateHz());
    if (takeRate != requiredRateHz && takeRate * 2 != requiredRateHz) {
        if (error) {
            *error = QStringLiteral("take is %1 Hz; the demo plays only %2 Hz and %3 Hz")
                         .arg(takeRate).arg(requiredRateHz).arg(requiredRateHz / 2);
        }
        m_reader.close();
        return false;
    }
    if (m_reader.frameCount() <= 0) {
        if (error)
            *error = QStringLiteral("take has no frames");
        m_reader.close();
        return false;
    }
    m_outRateHz = requiredRateHz;
    m_upsample = takeRate != requiredRateHz;
    m_pendingZero = false;
    m_centerHz = m_reader.centreAt(0);
    m_history.assign(kTaps - 1, {});
    m_noiseDelay.assign(kTaps / 2, {});

    // The take's noise floor, for the part of the pan the take does not
    // cover. Over a second of a band that is mostly noise, the median sample
    // power of complex Gaussian noise is ln 2 times its mean, and the median
    // shrugs off the few strong signals.
    {
        const std::size_t n = std::min<std::size_t>(std::size_t(m_reader.sampleRateHz()),
                                                    std::size_t(m_reader.frameCount()));
        std::vector<std::complex<float>> probe(n);
        const std::size_t got = m_reader.read(probe.data(), n);
        std::vector<float> power(got);
        for (std::size_t i = 0; i < got; ++i)
            power[i] = std::norm(probe[i]);
        if (!power.empty()) {
            std::nth_element(power.begin(), power.begin() + power.size() / 2, power.end());
            m_noiseSigma = std::sqrt(power[power.size() / 2] / 0.6931472f / 2.0f);
        }
        m_reader.seek(0);
    }
    // Measured at the take's rate. The same floor per hertz at twice the rate
    // is twice the power per sample.
    if (m_upsample)
        m_noiseSigma *= 1.41421356f;

    // The level reference: scale the take so the radio's S-meter band reads
    // the radio's S-meter value on the demo's meter.
    const auto& ref = m_reader.levelRef();
    if (ref.valid && std::isfinite(dbmAtFullScale)) {
        const double c = m_reader.centreAt(0);
        const double p = bandPower(ref.loHz - c, ref.hiHz - c);
        if (p > 0.0) {
            m_levelGainDb = ref.dbm - (dbmAtFullScale + 10.0 * std::log10(p));
            m_gain = float(std::pow(10.0, m_levelGainDb / 20.0));
            m_noiseSigma *= m_gain;
            m_levelCalibrated = true;
        }
    }
    return true;
}

void IqFileSource::readLooping(std::complex<float>* out, std::size_t count)
{
    std::size_t done = 0;
    bool rewound = false;
    while (done < count) {
        const std::size_t got = m_reader.read(out + done, count - done);
        done += got;
        if (done < count) {
            // A read that returns nothing straight after a rewind is a broken
            // file, not an end: pad with silence rather than spin.
            if ((got == 0 && rewound) || !m_reader.seek(0)) {
                std::fill(out + done, out + count, std::complex<float>{});
                return;
            }
            ++m_loops;
            rewound = true;
        }
    }
}

// The take at the demo's rate. A half-rate take is zero-stuffed (each frame,
// times two to keep its level, then a zero); the image that leaves either side
// of the take's own band is removed by the band-limiting filter in fill().
void IqFileSource::readAtOutputRate(std::complex<float>* out, std::size_t count)
{
    if (!m_upsample) {
        readLooping(out, count);
        return;
    }
    std::size_t i = 0;
    if (m_pendingZero && count > 0) {
        out[i++] = {};
        m_pendingZero = false;
    }
    const std::size_t frames = (count - i + 1) / 2;
    m_native.resize(frames);
    readLooping(m_native.data(), frames);
    for (std::size_t k = 0; k < frames; ++k) {
        out[i++] = m_native[k] * 2.0f;
        if (i < count)
            out[i++] = {};
        else
            m_pendingZero = true;
    }
}

// A complex band-pass over [lo, hi] at rate fs (odd length, linear phase).
std::vector<std::complex<float>> IqFileSource::bandPass(double fs, double lo, double hi)
{
    std::vector<std::complex<float>> taps(kTaps);
    if (hi <= lo)
        return taps;   // nothing to pass: all taps zero
    const double centre = (lo + hi) / 2.0;
    const double half = (hi - lo) / 2.0;   // low-pass half-width
    const int mid = kTaps / 2;
    for (int n = 0; n < kTaps; ++n) {
        const int k = n - mid;
        const double x = kTwoPi * half / fs * k;
        const double lp = (k == 0) ? 2.0 * half / fs : std::sin(x) / (kTwoPi / 2.0 * k);
        const double w = 0.42 - 0.5 * std::cos(kTwoPi * n / (kTaps - 1))
                         + 0.08 * std::cos(2.0 * kTwoPi * n / (kTaps - 1));   // Blackman
        const double ph = kTwoPi * centre / fs * k;
        taps[n] = std::complex<float>(float(lp * w * std::cos(ph)), float(lp * w * std::sin(ph)));
    }
    return taps;
}

// A complex band-pass that keeps only what the take really covers after the
// mix. Mixing by -offset moves the take's band [-fs/2, fs/2] to
// [-fs/2 - offset, fs/2 - offset]; the part beyond +/-fs/2 wraps round, and it
// lands exactly where the take has nothing to show. The pass band is the
// overlap of the moved band with the output, less a guard at each edge.
// For a half-rate take the take's band is half the output's, and the same
// filter removes the zero-stuffing image, at any offset including none.
void IqFileSource::designFilter(double offsetHz)
{
    const double fs = m_outRateHz;
    const double takeFs = m_reader.sampleRateHz();
    const double guard = kEdgeGuardFraction * takeFs;
    const double lo = std::max(-fs / 2.0, -takeFs / 2.0 - offsetHz) + guard;
    const double hi = std::min(fs / 2.0, takeFs / 2.0 - offsetHz) - guard;
    m_taps = bandPass(fs, lo, hi);
    m_filterOffsetHz = offsetHz;
    m_filterValid = true;
}

// Over the whole take, one block in eight, so a long take costs well under a
// second at open. Matches the S-meter, which was averaged over the take too.
double IqFileSource::bandPower(double loHz, double hiHz)
{
    const auto taps = bandPass(m_reader.sampleRateHz(), loHz, hiHz);
    constexpr std::size_t kBlock = 4096;
    std::vector<std::complex<float>> buf(kBlock);
    double sum = 0.0;
    int64_t n = 0;
    const int64_t frames = m_reader.frameCount();
    for (int64_t start = 0; start + int64_t(kBlock) <= frames; start += 8 * int64_t(kBlock)) {
        if (!m_reader.seek(start) || m_reader.read(buf.data(), kBlock) != kBlock)
            break;
        for (std::size_t i = kTaps - 1; i < kBlock; ++i) {
            std::complex<float> acc{};
            for (int k = 0; k < kTaps; ++k)
                acc += taps[k] * buf[i - k];
            sum += std::norm(acc);
            ++n;
        }
    }
    m_reader.seek(0);
    return n > 0 ? sum / double(n) : 0.0;
}

void IqFileSource::fill(std::complex<float>* out, std::size_t count)
{
    readAtOutputRate(out, count);
    if (m_gain != 1.0f) {
        for (std::size_t n = 0; n < count; ++n)
            out[n] *= m_gain;
    }

    // Where the take is now (a retune event moves it) relative to the receiver.
    const double offsetHz = m_centerHz - recordedCenterHz();
    const double fs = m_outRateHz;
    const double takeFs = m_reader.sampleRateHz();
    if (offsetHz == 0.0 && !m_upsample) {
        // On the take's own centre: the recording as it is. Keep the filter's
        // history current so a later move starts without a click of stale data.
        const std::size_t keep = std::min<std::size_t>(count, kTaps - 1);
        std::rotate(m_history.begin(), m_history.begin() + keep, m_history.end());
        std::copy(out + count - keep, out + count, m_history.end() - keep);
        return;
    }
    if (std::abs(offsetHz) >= (fs + takeFs) / 2.0) {
        // Wholly off the take: a quiet band at the take's own floor.
        for (std::size_t n = 0; n < count; ++n)
            out[n] = noiseSample();
        return;
    }

    // Mix every recorded signal to its own RF relative to the new centre.
    const double step = -kTwoPi * offsetHz / fs;
    for (std::size_t n = 0; n < count; ++n) {
        out[n] *= std::complex<float>(float(std::cos(m_phase)), float(std::sin(m_phase)));
        m_phase += step;
    }
    m_phase = std::fmod(m_phase, kTwoPi);

    if (!m_filterValid || offsetHz != m_filterOffsetHz)
        designFilter(offsetHz);

    // The take where it covers the pan, noise at its floor where it does not:
    //   out = h * (take - noise) + noise delayed by the filter's group delay,
    // which is h * take plus noise through the COMPLEMENT of h. Without the
    // noise the uncovered part is exact zero, -200 dBm, and drags the
    // waterfall's automatic black level a hundred dB down.
    m_work.resize(m_history.size() + count);
    std::copy(m_history.begin(), m_history.end(), m_work.begin());
    for (std::size_t n = 0; n < count; ++n) {
        const std::complex<float> noise = noiseSample();
        m_work[m_history.size() + n] = out[n] - noise;
        // The same noise, kTaps/2 samples late: the filter's group delay.
        out[n] = m_noiseDelay[m_noisePos];
        m_noiseDelay[m_noisePos] = noise;
        m_noisePos = (m_noisePos + 1) % m_noiseDelay.size();
    }
    for (std::size_t n = 0; n < count; ++n) {
        std::complex<float> acc{};
        const std::complex<float>* x = m_work.data() + n + kTaps - 1;
        for (int k = 0; k < kTaps; ++k)
            acc += m_taps[k] * *(x - k);
        out[n] += acc;
    }
    std::copy(m_work.end() - (kTaps - 1), m_work.end(), m_history.begin());
}

}  // namespace AetherSDR
