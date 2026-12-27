// IqFileSource (RFC #7880): a recorded take as the demo radio's antenna.
// Socket-free; CONSTRUCTED takes (noise plus one tone) go to a temporary folder.
// Covers the take's rate against the demo's: the same rate plays as recorded,
// half the rate is brought up to the demo's rate with no image, any other
// rate is refused.

#include "core/backends/sim/IqFileSource.h"

#include <QFile>
#include <QTemporaryDir>

#include <cmath>
#include <complex>
#include <cstdio>
#include <random>
#include <vector>

using namespace AetherSDR;

namespace {

int failures = 0;
constexpr double kTwoPi = 6.283185307179586;
constexpr double kCentreHz = 7100000.0;
constexpr double kToneHz = 10000.0;      // above the take's centre
constexpr double kToneAmp = 0.005;       // full scale = 1
constexpr double kNoiseSigma = 0.01;     // per component

void check(bool ok, const char* what)
{
    std::printf("[%s] %s\n", ok ? " OK " : "FAIL", what);
    if (!ok) { ++failures; }
}

// CONSTRUCTED: Gaussian noise plus one tone, in the recorder's layout
// (float32 I,Q at int16 full scale, .meta and .events beside it).
QString writeTake(const QTemporaryDir& dir, const char* name, int rateHz, int frames,
                  std::vector<std::complex<float>>* samples = nullptr)
{
    const QString path = dir.filePath(QString::fromLatin1(name));
    std::mt19937 rng(4600u);
    std::normal_distribution<float> gauss(0.0f, float(kNoiseSigma));
    std::vector<float> raw(std::size_t(frames) * 2);
    for (int n = 0; n < frames; ++n) {
        const double ph = kTwoPi * kToneHz / rateHz * n;
        const float i = float(kToneAmp * std::cos(ph)) + gauss(rng);
        const float q = float(kToneAmp * std::sin(ph)) + gauss(rng);
        raw[std::size_t(n) * 2] = i * 32768.0f;
        raw[std::size_t(n) * 2 + 1] = q * 32768.0f;
        if (samples) { samples->push_back({i, q}); }
    }
    QFile f(path);
    if (!f.open(QIODevice::WriteOnly)) { return {}; }
    f.write(reinterpret_cast<const char*>(raw.data()), qint64(raw.size() * sizeof(float)));
    f.close();
    QFile meta(path + QStringLiteral(".meta"));
    if (!meta.open(QIODevice::WriteOnly)) { return {}; }
    meta.write(QStringLiteral("start_utc: 2026-12-26T00:00:00.000Z\n"
                              "start_unix_us: 1798243200000000\n"
                              "center_hz: %1\nrate_hz: %2\nevents: complete\nframes: %3\n")
                   .arg(qint64(kCentreHz)).arg(rateHz).arg(frames).toUtf8());
    meta.close();
    QFile events(path + QStringLiteral(".events"));
    if (!events.open(QIODevice::WriteOnly)) { return {}; }
    events.write(QStringLiteral("0 centre %1\n").arg(qint64(kCentreHz)).toUtf8());
    return path;
}

// Amplitude of the component at hz (full scale = 1), over n samples.
double amplitudeAt(const std::vector<std::complex<float>>& x, std::size_t from, std::size_t n,
                   double hz, double rateHz)
{
    std::complex<double> acc{};
    for (std::size_t k = 0; k < n; ++k) {
        const double ph = -kTwoPi * hz / rateHz * double(k);
        acc += std::complex<double>(x[from + k]) * std::complex<double>(std::cos(ph), std::sin(ph));
    }
    return std::abs(acc) / double(n);
}

// Mean power per bin over [loHz, hiHz], from 48 spot frequencies.
double floorPower(const std::vector<std::complex<float>>& x, std::size_t from, std::size_t n,
                  double loHz, double hiHz, double rateHz)
{
    double sum = 0.0;
    const int spots = 48;
    for (int s = 0; s < spots; ++s) {
        const double hz = loHz + (hiHz - loHz) * (s + 0.5) / spots;
        const double a = amplitudeAt(x, from, n, hz, rateHz);
        sum += a * a;
    }
    return sum / spots;
}

double db(double ratio) { return 20.0 * std::log10(ratio); }

}  // namespace

int main()
{
    QTemporaryDir dir;
    check(dir.isValid(), "temporary folder");
    constexpr int kDemoRate = 192000;
    constexpr std::size_t kSkip = 4096;          // past the filter's start
    constexpr std::size_t kN = std::size_t(1) << 18;

    // --- A take at the demo's own rate plays as recorded. ---
    {
        std::vector<std::complex<float>> recorded;
        const QString path = writeTake(dir, "same.cf32", kDemoRate, 40000, &recorded);
        IqFileSource src;
        QString error;
        check(src.open(path, kDemoRate, &error), "192 kHz take opens in the 192 kHz demo");
        check(src.sampleRateHz() == kDemoRate && src.takeRateHz() == kDemoRate, "same rate: both rates 192 kHz");
        std::vector<std::complex<float>> out(30000);
        src.fill(out.data(), out.size());
        double worst = 0.0;
        for (std::size_t n = 0; n < out.size(); ++n)
            worst = std::max(worst, double(std::abs(out[n] - recorded[n])));
        check(worst < 1e-6, "same rate, on the take's centre: the samples as recorded");
    }

    // --- A take at half the demo's rate is brought up to it. ---
    const QString halfPath = writeTake(dir, "half.cf32", kDemoRate / 2, 400000);
    std::vector<std::complex<float>> whole(kSkip + kN);
    {
        IqFileSource src;
        QString error;
        const bool opened = src.open(halfPath, kDemoRate, &error);
        check(opened, "96 kHz take opens in the 192 kHz demo");
        if (!opened) {
            std::printf("       open said: %s\n", qPrintable(error));
            std::printf("\n%d failure(s)\n", failures + 0);
            return 1;
        }
        check(src.sampleRateHz() == kDemoRate, "half rate: output is at the demo's 192 kHz");
        check(src.takeRateHz() == kDemoRate / 2, "half rate: the take's own rate is still reported");
        src.fill(whole.data(), whole.size());

        const double tone = amplitudeAt(whole, kSkip, kN, kToneHz, kDemoRate);
        std::printf("       tone at +10 kHz: %.2f dB against the recorded level\n", db(tone / kToneAmp));
        check(std::abs(db(tone / kToneAmp)) < 0.5, "half rate: the tone is at +10 kHz at its recorded level");

        // Zero-stuffing puts a copy of the tone 96 kHz away, at -86 kHz.
        const double image = amplitudeAt(whole, kSkip, kN, kToneHz - kDemoRate / 2.0, kDemoRate);
        std::printf("       image at -86 kHz: %.1f dB below the tone\n", -db(image / tone));
        check(db(image / tone) < -30.0, "half rate: no image of the tone 96 kHz away");

        // The pan either side of the take carries noise at the take's own floor.
        const double covered = floorPower(whole, kSkip, kN, 20000.0, 36000.0, kDemoRate);
        const double outside = floorPower(whole, kSkip, kN, 60000.0, 90000.0, kDemoRate);
        std::printf("       floor outside the take: %+.1f dB against the floor inside\n",
                    10.0 * std::log10(outside / covered));
        check(std::abs(10.0 * std::log10(outside / covered)) < 2.0,
              "half rate: the floor outside the take matches the floor inside");
    }

    // --- Odd-sized fills give the same samples as one fill. ---
    {
        IqFileSource src;
        QString error;
        src.open(halfPath, kDemoRate, &error);
        std::vector<std::complex<float>> pieces(20000);
        std::size_t done = 0;
        const std::size_t sizes[] = {333, 1, 1024, 7, 4095};
        for (std::size_t i = 0; done < pieces.size(); ++i) {
            const std::size_t n = std::min(sizes[i % 5], pieces.size() - done);
            src.fill(pieces.data() + done, n);
            done += n;
        }
        double worst = 0.0;
        for (std::size_t n = 0; n < pieces.size(); ++n)
            worst = std::max(worst, double(std::abs(pieces[n] - whole[n])));
        std::printf("       largest difference, odd fills against one fill: %.2g\n", worst);
        check(worst < 1e-5, "half rate: odd-sized fills match one fill");
    }

    // --- A half-rate take still follows the receiver. ---
    {
        IqFileSource src;
        QString error;
        src.open(halfPath, kDemoRate, &error);
        src.setCenterHz(kCentreHz + 30000.0);    // the tone is now 20 kHz BELOW the centre
        std::vector<std::complex<float>> out(kSkip + kN);
        src.fill(out.data(), out.size());
        const double tone = amplitudeAt(out, kSkip, kN, kToneHz - 30000.0, kDemoRate);
        const double old = amplitudeAt(out, kSkip, kN, kToneHz, kDemoRate);
        std::printf("       after a 30 kHz move: tone at -20 kHz %.2f dB, old place %.1f dB below it\n",
                    db(tone / kToneAmp), -db(old / tone));
        check(std::abs(db(tone / kToneAmp)) < 0.5, "half rate, receiver moved 30 kHz: the tone moves with it");
        check(db(old / tone) < -30.0, "half rate, receiver moved 30 kHz: nothing left at the old place");
    }

    // --- Any other rate is refused, and says which rates play. ---
    {
        const QString path = writeTake(dir, "quarter.cf32", 48000, 4800);
        IqFileSource src;
        QString error;
        check(!src.open(path, kDemoRate, &error), "48 kHz take is refused by the 192 kHz demo");
        check(error.contains(QStringLiteral("48000")) && error.contains(QStringLiteral("192000"))
                  && error.contains(QStringLiteral("96000")),
              "the refusal names the take's rate and both rates that play");
    }

    std::printf("\n%d failure(s)\n", failures);
    return failures == 0 ? 0 : 1;
}
