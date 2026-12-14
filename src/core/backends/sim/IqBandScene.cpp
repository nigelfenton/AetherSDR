#include "core/backends/sim/IqBandScene.h"

#include "core/backends/sim/DemoRadioConstants.h"
#include "core/dsp/WdspChannel.h"

#include <fftw3.h>

#include <algorithm>
#include <chrono>
#include <cmath>

namespace AetherSDR {

static_assert(IqBandScene::kSampleRateHz == DemoRadio::kIqSampleRateHz,
              "the pan span is the I/Q rate; the scene must run at it");

namespace {

constexpr double kTwoPi = 6.283185307179586;

// One key-down interval of the CW ID, in seconds from the start of the cycle.
struct KeySpan { double on; double off; };

const std::vector<KeySpan>& cwSchedule(double* cycleSeconds)
{
    // 18 WPM PARIS timing: dit = 1.2 / wpm. Element gap 1 dit, character gap
    // 3, word gap 7 (#4593). "DEMO" is not a callsign; nobody owns it.
    static double total = 0.0;
    static const std::vector<KeySpan> spans = [] {
        static const char* kMessage = "CQ CQ DE DEMO DEMO K";
        auto code = [](char c) -> const char* {
            switch (c) {
            case 'A': return ".-";    case 'B': return "-...";  case 'C': return "-.-.";
            case 'D': return "-..";   case 'E': return ".";     case 'F': return "..-.";
            case 'G': return "--.";   case 'H': return "....";  case 'I': return "..";
            case 'J': return ".---";  case 'K': return "-.-";   case 'L': return ".-..";
            case 'M': return "--";    case 'N': return "-.";    case 'O': return "---";
            case 'P': return ".--.";  case 'Q': return "--.-";  case 'R': return ".-.";
            case 'S': return "...";   case 'T': return "-";     case 'U': return "..-";
            case 'V': return "...-";  case 'W': return ".--";   case 'X': return "-..-";
            case 'Y': return "-.--";  case 'Z': return "--..";
            default: return "";
            }
        };
        constexpr double dit = 1.2 / 18.0;
        std::vector<KeySpan> out;
        double t = 0.0;
        for (const char* p = kMessage; *p; ++p) {
            if (*p == ' ') { t += 4.0 * dit; continue; }
            for (const char* e = code(*p); *e; ++e) {
                const double len = (*e == '-' ? 3.0 : 1.0) * dit;
                out.push_back({t, t + len});
                t += len + dit;
            }
            t += 2.0 * dit;
        }
        total = t + 3.0;   // three seconds of listening before the next call
        return out;
    }();
    *cycleSeconds = total;
    return spans;
}

struct RttySegment { double end; bool mark; };

const std::vector<RttySegment>& rttySchedule(double* cycleSeconds)
{
    // The framing NoiseMixer::keyRtty() sends and RttyDecoder expects: ITA2,
    // 45.45 baud, start bit (space), five data bits LSB first, 1.5 stop bits
    // (mark), after one second of idle mark.
    static double total = 0.0;
    static const std::vector<RttySegment> segments = [] {
        static const char kLetters[] = "\0E\nA SIU\rDRJNFCKTZLWHYPQOBG\x1BMXV";
        static const char* kMessage = "RYRYRY CQ CQ DE DEMO DEMO K\r\n";
        constexpr double bit = 1.0 / 45.45;
        std::vector<RttySegment> s;
        double t = 0.0;
        auto add = [&](double d, bool mark) { t += d; s.push_back({t, mark}); };
        auto character = [&](int code) {
            add(bit, false);
            for (int i = 0; i < 5; ++i) add(bit, ((code >> i) & 1) != 0);
            add(1.5 * bit, true);
        };
        add(1.0, true);
        character(31);
        for (const char* p = kMessage; *p; ++p) {
            for (int code = 1; code < 31; ++code) {
                if (kLetters[code] == *p) { character(code); break; }
            }
        }
        total = t;
        return s;
    }();
    *cycleSeconds = total;
    return segments;
}

constexpr int kFt8Costas[7] = {3, 1, 4, 0, 6, 5, 2};

std::uint32_t mix32(std::uint32_t x)
{
    x ^= x >> 16; x *= 0x7feb352dU; x ^= x >> 15; x *= 0x846ca68bU; x ^= x >> 16;
    return x;
}

int ft8Tone(std::uint32_t seed, std::uint64_t cycle, int symbol)
{
    if (symbol < 7) return kFt8Costas[symbol];
    if (symbol >= 36 && symbol < 43) return kFt8Costas[symbol - 36];
    if (symbol >= 72) return kFt8Costas[symbol - 72];
    return static_cast<int>(mix32(seed ^ static_cast<std::uint32_t>(cycle * 2654435761ULL)
                                  ^ static_cast<std::uint32_t>(symbol * 40503U)) % 8U);
}

}  // namespace

double IqBandScene::Overs::gain(double t)
{
    auto length = [this](bool talk) {
        const double u = mix32(seed ^ (index * 0x9E3779B9U)) * (1.0 / 4294967296.0);
        return talk ? kOverMinSeconds + u * (kOverMaxSeconds - kOverMinSeconds)
                    : kPauseMinSeconds + u * (kPauseMaxSeconds - kPauseMinSeconds);
    };
    if (segEnd < 0.0 || t < segStart) {
        segStart = 0.0;
        index = 0;
        talking = startTalking;
        segEnd = length(talking);
    }
    while (t >= segEnd) {
        segStart = segEnd;
        ++index;
        talking = !talking;
        segEnd = segStart + length(talking);
    }
    if (!talking)
        return 0.0;
    constexpr double kRamp = 0.25;
    const double g = std::min({1.0, (t - segStart) / kRamp, (segEnd - t) / kRamp});
    return std::max(0.0, g);
}

std::complex<float> IqBandScene::Osc::step(double offsetHz)
{
    const std::complex<float> c(static_cast<float>(std::cos(phase)),
                                static_cast<float>(std::sin(phase)));
    phase += kTwoPi * offsetHz / kSampleRateHz;
    if (phase > kTwoPi || phase < -kTwoPi)
        phase = std::fmod(phase, kTwoPi);
    return c;
}

IqBandScene::IqBandScene(const NoiseMixer* state) : m_state(state)
{
    const auto now = std::chrono::system_clock::now().time_since_epoch();
    const double seconds = std::chrono::duration<double>(now).count();
    m_epochSeconds = std::fmod(seconds, kFt8CycleSeconds);
    m_ft8 = {
        {520.0, -9.0, 0, 0x1111U, {}, 0.0},
        {1040.0, -14.0, 1, 0x2222U, {}, 0.0},
        {1530.0, -6.0, 0, 0x3333U, {}, 0.0},
        {1890.0, -12.0, 1, 0x4444U, {}, 0.0},
        {2210.0, -17.0, 0, 0x5555U, {}, 0.0},
    };
    for (auto& st : m_ft8)
        st.levelDb -= kFt8LevelCutDb;
    m_voiceOvers.seed = 0x51A7U;
    m_voiceOvers.startTalking = true;
    m_bgVoices[0].overs.seed = 0xB6A1U;
    m_bgVoices[0].overs.startTalking = false;
    m_bgVoices[0].pos = kUnplaced;
    m_bgVoices[1].overs.seed = 0xB6A2U;
    m_bgVoices[1].overs.startTalking = true;
    m_bgVoices[1].pos = kUnplaced;
    placeAround(m_centerHz);
}

void IqBandScene::placeAround(double homeHz)
{
    using C = NoiseMixer::Channel;
    m_stationHz[C::Voice] = homeHz;
    m_stationHz[C::Birdie] = homeHz + 1200.0;
    m_stationHz[C::Cw] = homeHz - 38000.0;
    m_stationHz[C::Rtty] = homeHz - 15000.0;
    m_stationHz[C::RttyReversed] = homeHz - 11000.0;
    m_ft8DialHz = homeHz - 26000.0;
    for (int i = 0; i < 2; ++i)
        m_bgVoices[i].hz = homeHz + kBackgroundVoiceOffsetHz[i];
}

void IqBandScene::setStationHz(NoiseMixer::Channel channel, double hz)
{
    m_stationHz[channel] = hz;
}

void IqBandScene::restartKeying(NoiseMixer::Channel channel)
{
    m_keyStartSeconds[channel] = static_cast<double>(m_sample) / kSampleRateHz;
    if (channel == NoiseMixer::Channel::Voice) {
        m_voiceOvers.reset();
        m_voicePos = 0;
    }
}

double IqBandScene::stationHz(NoiseMixer::Channel channel) const
{
    const auto it = m_stationHz.find(channel);
    return it == m_stationHz.end() ? 0.0 : it->second;
}

double IqBandScene::amplitudeForDbm(double dbm)
{
    return std::pow(10.0, (dbm - kDbmAtFullScale) / 20.0);
}

bool IqBandScene::on(NoiseMixer::Channel c) const
{
    return m_state && m_state->channel(c).enabled;
}

double IqBandScene::level(NoiseMixer::Channel c) const
{
    return m_state ? m_state->channel(c).levelDb : -200.0;
}

bool IqBandScene::inBand(double offsetHz) const
{
    return std::fabs(offsetHz) < 0.48 * kSampleRateHz;
}

double IqBandScene::noiseSigmaForLevel(double levelDb) const
{
    const double inSsbDbm = signalDbm(levelDb) - kNoiseBelowSignalDb;
    const double totalDbm = inSsbDbm + 10.0 * std::log10(kSampleRateHz / kSsbBandwidthHz);
    const double power = std::pow(10.0, (totalDbm - kDbmAtFullScale) / 10.0);
    return std::sqrt(power / 2.0);
}

double IqBandScene::uniform()
{
    m_rng += 0x9E3779B97F4A7C15ULL;
    std::uint64_t z = m_rng;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    z ^= z >> 31;
    return static_cast<double>(z >> 11) * (1.0 / 9007199254740992.0);
}

double IqBandScene::gauss()
{
    if (m_haveSpare) {
        m_haveSpare = false;
        return m_spare;
    }
    double u1 = uniform();
    if (u1 < 1e-300) u1 = 1e-300;
    const double u2 = uniform();
    const double r = std::sqrt(-2.0 * std::log(u1));
    m_spare = r * std::sin(kTwoPi * u2);
    m_haveSpare = true;
    return r * std::cos(kTwoPi * u2);
}

bool IqBandScene::voiceAvailable()
{
    if (!m_voiceTried)
        loadVoice();
    return !m_voice.empty();
}

void IqBandScene::loadVoice()
{
    // The clip becomes an ANALYTIC (single-sideband) signal at the scene rate
    // in one shot: FFT the 24 kHz clip, keep only the positive kVoiceLowHz-kVoiceHighHz
    // bins (doubled, so the analytic signal carries the clip's energy), place
    // them in a spectrum four times as long and inverse-transform. That is a
    // Hilbert transform, an SSB filter and a 4x interpolation at once, and
    // because the FFT is circular the loop point is seamless.
    m_voiceTried = true;
    const std::vector<float> pcm = NoiseMixer::readVoiceClip();
    if (pcm.empty())
        return;
    const int n = static_cast<int>(pcm.size());
    const int up = kSampleRateHz / NoiseMixer::kSampleRate;
    const int m = n * up;

    fftw_complex* x = nullptr;
    fftw_complex* y = nullptr;
    fftw_plan fwd = nullptr;
    fftw_plan inv = nullptr;
    {
        auto lock = WdspChannel::fftwSetupLock();
        x = static_cast<fftw_complex*>(fftw_malloc(sizeof(fftw_complex) * static_cast<std::size_t>(n)));
        y = static_cast<fftw_complex*>(fftw_malloc(sizeof(fftw_complex) * static_cast<std::size_t>(m)));
        fwd = fftw_plan_dft_1d(n, x, x, FFTW_FORWARD, FFTW_ESTIMATE);
        inv = fftw_plan_dft_1d(m, y, y, FFTW_BACKWARD, FFTW_ESTIMATE);
    }
    for (int i = 0; i < n; ++i) {
        x[i][0] = pcm[static_cast<std::size_t>(i)];
        x[i][1] = 0.0;
    }
    fftw_execute(fwd);
    for (int i = 0; i < m; ++i) {
        y[i][0] = 0.0;
        y[i][1] = 0.0;
    }
    const double binHz = static_cast<double>(NoiseMixer::kSampleRate) / n;
    constexpr double kLowHz = kVoiceLowHz;
    constexpr double kHighHz = kVoiceHighHz;
    constexpr double kEdgeHz = 100.0;
    for (int k = 1; k < n / 2; ++k) {
        const double f = k * binHz;
        if (f < kLowHz - kEdgeHz || f > kHighHz + kEdgeHz)
            continue;
        double w = 1.0;
        if (f < kLowHz)
            w = 0.5 + 0.5 * std::cos(kTwoPi / 2.0 * (kLowHz - f) / kEdgeHz);
        else if (f > kHighHz)
            w = 0.5 + 0.5 * std::cos(kTwoPi / 2.0 * (f - kHighHz) / kEdgeHz);
        y[k][0] = 2.0 * w * x[k][0] / n;
        y[k][1] = 2.0 * w * x[k][1] / n;
    }
    fftw_execute(inv);

    m_voice.resize(static_cast<std::size_t>(m));
    double peak = 0.0;
    for (int i = 0; i < m; ++i) {
        const std::complex<double> v(y[i][0], y[i][1]);
        peak = std::max(peak, std::abs(v));
        m_voice[static_cast<std::size_t>(i)] =
            std::complex<float>(static_cast<float>(v.real()), static_cast<float>(v.imag()));
    }
    if (peak > 0.0) {
        const float scale = static_cast<float>(1.0 / peak);
        for (auto& v : m_voice) v *= scale;
    }
    {
        auto lock = WdspChannel::fftwSetupLock();
        fftw_destroy_plan(fwd);
        fftw_destroy_plan(inv);
        fftw_free(x);
        fftw_free(y);
    }
}

double IqBandScene::cwKey(double t) const
{
    double cycle = 0.0;
    const auto& spans = cwSchedule(&cycle);
    const double pos = std::fmod(t, cycle);
    const auto it = std::upper_bound(spans.begin(), spans.end(), pos,
                                     [](double p, const KeySpan& s) { return p < s.off; });
    if (it == spans.end() || pos < it->on)
        return 0.0;
    constexpr double kEdge = 0.005;
    const double into = pos - it->on;
    const double left = it->off - pos;
    if (into < kEdge) return 0.5 - 0.5 * std::cos(kTwoPi / 2.0 * into / kEdge);
    if (left < kEdge) return 0.5 - 0.5 * std::cos(kTwoPi / 2.0 * left / kEdge);
    return 1.0;
}

bool IqBandScene::rttyMark(double t) const
{
    double cycle = 0.0;
    const auto& segments = rttySchedule(&cycle);
    const double pos = std::fmod(t, cycle);
    const auto it = std::upper_bound(segments.begin(), segments.end(), pos,
                                     [](double p, const RttySegment& s) { return p < s.end; });
    return it == segments.end() ? true : it->mark;
}

void IqBandScene::fill(std::complex<float>* out, std::size_t count)
{
    using C = NoiseMixer::Channel;
    const double fs = kSampleRateHz;

    double floorVar = 0.0;
    for (C c : {C::White, C::Pink}) {
        if (on(c)) {
            const double s = noiseSigmaForLevel(level(c));
            floorVar += s * s;
        }
    }
    const double floorSigma = std::sqrt(floorVar);

    const bool qrn = on(C::Qrn);
    const double qrnP = qrn ? std::max(0.0, m_state->channel(C::Qrn).rate > 0 ? m_state->channel(C::Qrn).rate : 12.0) / fs : 0.0;
    const double qrnAmp = qrn ? amplitudeForDbm(signalDbm(level(C::Qrn)) + 12.0) : 0.0;
    const double qrnDecay = std::pow(0.86, 24000.0 / fs);

    const bool crashes = on(C::Crashes);
    const double crashP = crashes ? (m_state->channel(C::Crashes).rate > 0 ? m_state->channel(C::Crashes).rate : 0.4) / fs : 0.0;
    const double crashSigma = crashes ? noiseSigmaForLevel(level(C::Crashes) + 18.0) : 0.0;
    const double crashDecay = std::pow(0.9995, 24000.0 / fs);

    const bool power = on(C::Powerline);
    const double mainsHz = power && m_state->channel(C::Powerline).freq > 0 ? m_state->channel(C::Powerline).freq : 60.0;
    const double powerSigma = power ? noiseSigmaForLevel(level(C::Powerline) + 14.0) : 0.0;

    const bool hash = on(C::Hash);
    const double hashPrf = hash && m_state->channel(C::Hash).prf > 0 ? m_state->channel(C::Hash).prf : 120.0;
    const double hashSigma = hash ? noiseSigmaForLevel(level(C::Hash)) : 0.0;

    const bool wood = on(C::Woodpecker);
    const double woodPrf = wood && m_state->channel(C::Woodpecker).prf > 0 ? m_state->channel(C::Woodpecker).prf : 10.0;
    const double woodSigma = wood ? noiseSigmaForLevel(level(C::Woodpecker) + 6.0) : 0.0;

    const double birdieOff = stationHz(C::Birdie) - m_centerHz;
    const bool birdie = on(C::Birdie) && inBand(birdieOff);
    const double birdieAmp = amplitudeForDbm(signalDbm(level(C::Birdie)));

    const double cwOff = stationHz(C::Cw) - m_centerHz;
    const bool cw = on(C::Cw) && inBand(cwOff);
    const double cwAmp = amplitudeForDbm(signalDbm(level(C::Cw)));

    const double rttyOff = stationHz(C::Rtty) - m_centerHz;
    const bool rtty = on(C::Rtty) && inBand(rttyOff);
    const double rttyAmp = amplitudeForDbm(signalDbm(level(C::Rtty)));
    const double rttyRevOff = stationHz(C::RttyReversed) - m_centerHz;
    const bool rttyRev = on(C::RttyReversed) && inBand(rttyRevOff);
    const double rttyRevAmp = amplitudeForDbm(signalDbm(level(C::RttyReversed)));

    const double voiceOff = stationHz(C::Voice) - m_centerHz;
    const bool voice = on(C::Voice) && inBand(voiceOff) && voiceAvailable();
    const bool voiceLsb = voiceIsLowerSideband(stationHz(C::Voice));
    const float voiceAmp = static_cast<float>(amplitudeForDbm(signalDbm(level(C::Voice))));
    const double voiceT0 = m_keyStartSeconds[C::Voice];
    double bgOff[2];
    bool bg[2];
    float bgAmp[2];
    bool bgLsb[2];
    for (int b = 0; b < 2; ++b) {
        bgOff[b] = m_bgVoices[b].hz - m_centerHz;
        bg[b] = voice && inBand(bgOff[b]);
        bgAmp[b] = static_cast<float>(amplitudeForDbm(signalDbm(kBackgroundVoiceLevelDb[b])));
        bgLsb[b] = voiceIsLowerSideband(m_bgVoices[b].hz);
        if (bg[b] && m_bgVoices[b].pos == kUnplaced)
            m_bgVoices[b].pos = (m_voice.size() * static_cast<std::size_t>(b + 1)) / 3;
    }

    const double cwT0 = m_keyStartSeconds[C::Cw];
    const double rttyT0 = m_keyStartSeconds[C::Rtty];
    const double rttyRevT0 = m_keyStartSeconds[C::RttyReversed];
    const double ft8Off = m_ft8DialHz - m_centerHz;
    const bool ft8 = m_ft8On && inBand(ft8Off) && inBand(ft8Off + 3000.0);
    Osc& birdieOsc = m_osc[C::Birdie];
    Osc& cwOsc = m_osc[C::Cw];
    Osc& rttyOsc = m_osc[C::Rtty];
    Osc& rttyRevOsc = m_osc[C::RttyReversed];
    Osc& voiceOsc = m_osc[C::Voice];

    for (std::size_t i = 0; i < count; ++i) {
        const double t = m_epochSeconds + static_cast<double>(m_sample) / fs;
        std::complex<double> acc(0.0, 0.0);

        if (floorSigma > 0.0)
            acc += std::complex<double>(gauss(), gauss()) * floorSigma;

        if (qrn) {
            if (uniform() < qrnP) {
                m_qrnEnv = 0.4 + 0.6 * uniform();
                m_qrnDir = std::polar(1.0, kTwoPi * uniform());
            }
            if (m_qrnEnv > 1e-4) {
                acc += m_qrnDir * (m_qrnEnv * qrnAmp)
                       + std::complex<double>(gauss(), gauss()) * (0.3 * m_qrnEnv * qrnAmp);
                m_qrnEnv *= qrnDecay;
            }
        }
        if (crashes) {
            if (uniform() < crashP)
                m_crashEnv = 1.0;
            if (m_crashEnv > 1e-3) {
                acc += std::complex<double>(gauss(), gauss()) * (crashSigma * m_crashEnv);
                m_crashEnv *= crashDecay;
            }
        }
        if (power && std::fmod(t * 2.0 * mainsHz, 1.0) < 0.06)
            acc += std::complex<double>(gauss(), gauss()) * powerSigma;
        if (hash)
            acc += std::complex<double>(gauss(), gauss())
                   * (hashSigma * (std::fmod(t * hashPrf, 1.0) < 0.4 ? 1.0 : 0.15));
        if (wood && std::fmod(t * woodPrf, 1.0) < 0.05)
            acc += std::complex<double>(gauss(), gauss()) * woodSigma;

        if (birdie)
            acc += std::complex<double>(birdieOsc.step(birdieOff)) * birdieAmp;
        if (cw) {
            const double key = cwKey(t - m_epochSeconds - cwT0);
            const auto c = cwOsc.step(cwOff);
            if (key > 0.0)
                acc += std::complex<double>(c) * (key * cwAmp);
        }
        if (rtty) {
            const double f = rttyMark(t - m_epochSeconds - rttyT0) ? rttyOff : rttyOff - kRttyShiftHz;
            acc += std::complex<double>(rttyOsc.step(f)) * rttyAmp;
        }
        if (rttyRev) {
            const double f = rttyMark(t - m_epochSeconds - rttyRevT0) ? rttyRevOff - kRttyShiftHz : rttyRevOff;
            acc += std::complex<double>(rttyRevOsc.step(f)) * rttyRevAmp;
        }
        if (voice) {
            const double talk = m_voiceOvers.gain(t - m_epochSeconds - voiceT0);
            std::complex<float> v = m_voice[m_voicePos];
            if (++m_voicePos >= m_voice.size()) m_voicePos = 0;
            if (voiceLsb) v = std::conj(v);
            const auto c = voiceOsc.step(voiceOff);
            if (talk > 0.0)
                acc += std::complex<double>(v * c * voiceAmp) * talk;
        }
        for (int b = 0; b < 2; ++b) {
            if (!bg[b]) continue;
            BackgroundVoice& bv = m_bgVoices[b];
            const double talk = bv.overs.gain(t - m_epochSeconds);
            std::complex<float> v = m_voice[bv.pos];
            if (++bv.pos >= m_voice.size()) bv.pos = 0;
            if (bgLsb[b]) v = std::conj(v);
            const auto c = bv.osc.step(bgOff[b]);
            if (talk > 0.0)
                acc += std::complex<double>(v * c * bgAmp[b]) * talk;
        }
        if (ft8) {
            const double cycleT = std::fmod(t, kFt8CycleSeconds);
            const auto cycle = static_cast<std::uint64_t>(t / kFt8CycleSeconds);
            const double into = cycleT - kFt8StartSeconds;
            const double length = kFt8Symbols * kFt8SymbolSeconds;
            if (into >= 0.0 && into < length) {
                const int symbol = static_cast<int>(into / kFt8SymbolSeconds);
                const double ramp = std::min({1.0, into / 0.01, (length - into) / 0.01});
                for (auto& st : m_ft8) {
                    if (st.amplitude <= 0.0) st.amplitude = amplitudeForDbm(signalDbm(st.levelDb));
                    if (static_cast<int>(cycle % 2) != st.parity) continue;
                    const int tone = ft8Tone(st.seed, cycle, symbol);
                    const double f = ft8Off + st.audioHz + tone * kFt8ToneSpacingHz;
                    acc += std::complex<double>(st.osc.step(f))
                           * (ramp * st.amplitude);
                }
            }
        }

        out[i] = std::complex<float>(static_cast<float>(acc.real()), static_cast<float>(acc.imag()));
        ++m_sample;
    }
}

}  // namespace AetherSDR
