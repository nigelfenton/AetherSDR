// I/Q band demo -- the demo radio's synthetic band through the real receiver.
//
// SimSignalSource generates a 96 kHz slice of band as complex I/Q
// (IqBandScene) and runs it through Hl2RxDsp, the HL2's WDSP receiver. This
// test drives that chain synchronously and checks what an operator would:
//
//   * calibration: a station's carrier reads its intended dBm on the
//     panadapter row and on the S-meter;
//   * the sideband convention: a station above the dial is heard in USB and
//     NOT in LSB, draws to the RIGHT of centre, and the converse for one
//     below. Hl2RxDsp takes the HPSDR wire convention (the conjugate of
//     analytic I/Q); feed it analytic I/Q and every one of these mirrors;
//   * the filter flag is the audible passband: a tone just outside it is gone;
//   * a station switched off leaves both the spectrum and the audio;
//   * click-tuning to the CW station in CW mode hears it at the CW pitch.

#include "core/backends/hl2/Hl2RxDsp.h"
#include "core/backends/sim/IqBandScene.h"
#include "core/backends/sim/NoiseMixer.h"
#include "core/backends/sim/SimSignalSource.h"

#include <QCoreApplication>
#include <QElapsedTimer>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace AetherSDR;
using C = NoiseMixer::Channel;

namespace {

int g_failures = 0;
void check(bool cond, const char* what)
{
    std::printf("%s: %s\n", cond ? "PASS" : "FAIL", what);
    if (!cond) ++g_failures;
}

constexpr double kPi = 3.14159265358979323846;
constexpr int kAudioRate = NoiseMixer::kSampleRate;
constexpr double kCenterHz = 14.100e6;

struct Capture {
    std::vector<float> audio;      // left channel
    std::vector<float> row;        // last spectrum row, dBm
    std::vector<float> maxRow;     // per-bin maximum over the window
    int rows = 0;
    std::vector<float> meter;      // dBm readings
};

struct Rig {
    SimSignalSource src;
    Capture cap;
    Rig()
    {
        QObject::connect(src.dspForTest(), &hl2::Hl2RxDsp::audioReady,
                         [this](const std::vector<float>& stereo) {
            for (std::size_t k = 0; k + 1 < stereo.size(); k += 2)
                cap.audio.push_back(stereo[k]);
        });
        QObject::connect(&src, &SimSignalSource::spectrumFrameReady,
                         [this](int pan, quint64, const QByteArray& bytes) {
            if (pan != 0) return;
            const auto* p = reinterpret_cast<const float*>(bytes.constData());
            cap.row.assign(p, p + bytes.size() / static_cast<int>(sizeof(float)));
            if (cap.maxRow.size() != cap.row.size()) cap.maxRow = cap.row;
            for (std::size_t i = 0; i < cap.row.size(); ++i)
                cap.maxRow[i] = std::max(cap.maxRow[i], cap.row[i]);
            ++cap.rows;
        });
        QObject::connect(&src, &SimSignalSource::sliceLevelReady,
                         [this](int, float dbm) { cap.meter.push_back(dbm); });
        for (C c : NoiseMixer::allChannels())
            src.setNoiseEnabled(NoiseMixer::name(c), false);
        src.setFt8Enabled(false);
        src.setPanCenterMhz(kCenterHz / 1e6);
        src.setVfoMhz(kCenterHz / 1e6);
        src.setAgc(QStringLiteral("off"), 65);
        src.runFramesForTest(1);
        // The live rate cap is wall-clock; this rig runs faster than real
        // time, so take every row.
        src.dspForTest()->setSpectrumRateFps(0);
    }
    // Settle, then measure.
    void run(int warm = 120, int measure = 160)
    {
        src.runFramesForTest(warm);
        cap = {};
        src.runFramesForTest(measure);
    }
};

double rmsDb(const std::vector<float>& x)
{
    if (x.empty()) return -300.0;
    double s = 0.0;
    for (float v : x) s += static_cast<double>(v) * v;
    return 10.0 * std::log10(s / x.size() + 1e-30);
}

double toneDb(const std::vector<float>& x, double hz)
{
    if (x.empty()) return -300.0;
    double re = 0.0, im = 0.0;
    const double w = 2.0 * kPi * hz / kAudioRate;
    for (std::size_t k = 0; k < x.size(); ++k) {
        re += x[k] * std::cos(w * k);
        im += x[k] * std::sin(w * k);
    }
    const double amp = 2.0 * std::sqrt(re * re + im * im) / x.size();
    return 20.0 * std::log10(amp + 1e-30);
}

double dominantHz(const std::vector<float>& x)
{
    double best = -1.0, bestDb = -1e9;
    for (double f = 100.0; f < 4000.0; f += 10.0) {
        const double d = toneDb(x, f);
        if (d > bestDb) { bestDb = d; best = f; }
    }
    return best;
}

int peakBin(const std::vector<float>& row)
{
    return static_cast<int>(std::max_element(row.begin(), row.end()) - row.begin());
}

double binHz(const std::vector<float>& row)
{
    return static_cast<double>(IqBandScene::kSampleRateHz) / row.size();
}

double rowMaxIn(const std::vector<float>& row, double fromOffsetHz, double toOffsetHz)
{
    const int n = static_cast<int>(row.size());
    const double bw = binHz(row);
    int a = n / 2 + static_cast<int>(std::floor(fromOffsetHz / bw));
    int b = n / 2 + static_cast<int>(std::ceil(toOffsetHz / bw));
    a = std::clamp(a, 0, n - 1);
    b = std::clamp(b, 0, n - 1);
    return *std::max_element(row.begin() + a, row.begin() + b + 1);
}

double median(std::vector<float> v)
{
    if (v.empty()) return -300.0;
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
}

}  // namespace

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);

    // ---- calibration -----------------------------------------------------
    {
        Rig r;
        r.src.sceneForTest().setStationHz(C::Birdie, kCenterHz + 1000.0);
        r.src.setNoiseLevel(QStringLiteral("birdie"), -18.0);   // = -73 dBm, S9
        r.src.setNoiseEnabled(QStringLiteral("birdie"), true);
        r.src.sceneForTest().setStationHz(C::Birdie, kCenterHz + 1000.0);
        r.run();
        const double peak = r.cap.row.empty() ? -300.0
                                              : *std::max_element(r.cap.row.begin(), r.cap.row.end());
        const double meter = r.cap.meter.empty() ? -300.0 : r.cap.meter.back();
        std::printf("calibration: %d rows in the window\n", r.cap.rows);
        std::printf("calibration: S9 carrier -> row peak %.1f dBm, S-meter %.1f dBm (want -73)\n",
                    peak, meter);
        check(std::fabs(peak + 73.0) < 3.0, "a -73 dBm carrier reads -73 dBm (+/-3) on the panadapter");
        check(std::fabs(meter + 73.0) < 3.0, "a -73 dBm carrier reads -73 dBm (+/-3) on the S-meter");
    }

    // ---- sideband convention: tones above and below the dial ------------
    auto sideband = [](double stationOffsetHz, const char* mode) {
        Rig r;
        r.src.setMode(QString::fromLatin1(mode));
        r.src.setFilter(QString::fromLatin1(mode) == QLatin1String("LSB") ? -2900 : 100,
                        QString::fromLatin1(mode) == QLatin1String("LSB") ? -100 : 2900);
        r.src.setNoiseEnabled(QStringLiteral("birdie"), true);
        r.src.sceneForTest().setStationHz(C::Birdie, kCenterHz + 10000.0 + stationOffsetHz);
        r.src.setVfoMhz((kCenterHz + 10000.0) / 1e6);
        r.run();
        struct { double audioDb; double hz; int peak; int bins; } out{
            rmsDb(r.cap.audio), dominantHz(r.cap.audio), peakBin(r.cap.row),
            static_cast<int>(r.cap.row.size())};
        return out;
    };
    {
        const auto aboveUsb = sideband(+1000.0, "USB");
        const auto aboveLsb = sideband(+1000.0, "LSB");
        const auto belowLsb = sideband(-1000.0, "LSB");
        const auto belowUsb = sideband(-1000.0, "USB");
        std::printf("station 1 kHz ABOVE dial: USB %.1f dB @ %.0f Hz, LSB %.1f dB\n",
                    aboveUsb.audioDb, aboveUsb.hz, aboveLsb.audioDb);
        std::printf("station 1 kHz BELOW dial: LSB %.1f dB @ %.0f Hz, USB %.1f dB\n",
                    belowLsb.audioDb, belowLsb.hz, belowUsb.audioDb);
        check(aboveUsb.audioDb - aboveLsb.audioDb > 30.0,
              "a station above the dial is heard in USB and not in LSB (>30 dB)");
        check(std::fabs(aboveUsb.hz - 1000.0) < 30.0, "...at 1 kHz in USB");
        check(belowLsb.audioDb - belowUsb.audioDb > 30.0,
              "a station below the dial is heard in LSB and not in USB (>30 dB)");
        check(std::fabs(belowLsb.hz - 1000.0) < 30.0, "...at 1 kHz in LSB");

        // The same station on the panadapter: 11 kHz above centre must be
        // drawn right of centre, at its frequency.
        const double bw = static_cast<double>(IqBandScene::kSampleRateHz) / aboveUsb.bins;
        const double drawnHz = (aboveUsb.peak - aboveUsb.bins / 2) * bw;
        std::printf("station at centre+11000 Hz drawn at centre%+.0f Hz\n", drawnHz);
        check(std::fabs(drawnHz - 11000.0) < 2.0 * bw,
              "a station above centre draws above centre, at its frequency");
    }

    // ---- the voice station: true SSB ------------------------------------
    {
        auto voice = [](double dialHz, const char* mode) {
            Rig r;
            r.src.setPanCenterMhz(dialHz / 1e6);
            r.src.setMode(QString::fromLatin1(mode));
            const bool lsb = QString::fromLatin1(mode) == QLatin1String("LSB");
            r.src.setFilter(lsb ? -2900 : 100, lsb ? -100 : 2900);
            r.src.setVfoMhz(dialHz / 1e6);
            r.src.setNoiseEnabled(QStringLiteral("voice"), true);   // lands on the dial
            r.run(120, 600);
            return rmsDb(r.cap.audio);
        };
        const double u20 = voice(14.200e6, "USB"), l20 = voice(14.200e6, "LSB");
        const double l40 = voice(7.150e6, "LSB"), u40 = voice(7.150e6, "USB");
        std::printf("voice on 20 m: USB %.1f dB, LSB %.1f dB; on 40 m: LSB %.1f dB, USB %.1f dB\n",
                    u20, l20, l40, u40);
        check(u20 - l20 > 25.0, "the 20 m phone station is USB: heard in USB, not in LSB");
        check(l40 - u40 > 25.0, "the 40 m phone station is LSB: heard in LSB, not in USB");
    }

    // ---- filter: the flag is the audible passband -----------------------
    {
        auto through = [](double offsetHz, int lo, int hi, const char* mode) {
            Rig r;
            r.src.setMode(QString::fromLatin1(mode));
            r.src.setFilter(lo, hi);
            r.src.setNoiseEnabled(QStringLiteral("birdie"), true);
            r.src.sceneForTest().setStationHz(C::Birdie, kCenterHz + offsetHz);
            r.run();
            return rmsDb(r.cap.audio);
        };
        const double in = through(1500.0, 100, 2900, "USB");
        const double out = through(3400.0, 100, 2900, "USB");
        std::printf("USB 100-2900: tone at +1500 %.1f dB, at +3400 %.1f dB\n", in, out);
        check(in - out > 30.0, "USB: a tone 500 Hz past the filter's high edge is gone (>30 dB)");

        const double cwOn = through(0.0, -250, 250, "CW");
        const double cwOff = through(500.0, -250, 250, "CW");
        std::printf("CW +/-250: tone on the marker %.1f dB, 500 Hz up %.1f dB\n", cwOn, cwOff);
        check(cwOn - cwOff > 30.0, "CW: a tone 500 Hz off a 500 Hz filter is gone (>30 dB)");
    }

    // ---- a station switched off leaves spectrum AND audio ---------------
    {
        Rig r;
        r.src.setNoiseEnabled(QStringLiteral("white"), true);
        r.src.setNoiseLevel(QStringLiteral("white"), -40.0);
        r.src.setNoiseEnabled(QStringLiteral("voice"), true);
        r.run(120, 600);
        const double audioOn = rmsDb(r.cap.audio);
        const double specOn = rowMaxIn(r.cap.maxRow, 300.0, 2900.0);
        const double floorDb = median(r.cap.row);
        r.src.setNoiseEnabled(QStringLiteral("voice"), false);
        r.run(120, 600);
        const double audioOff = rmsDb(r.cap.audio);
        const double specOff = rowMaxIn(r.cap.maxRow, 300.0, 2900.0);
        std::printf("voice on: audio %.1f dB, spectrum %.1f dBm; off: audio %.1f dB, spectrum %.1f dBm (floor %.1f)\n",
                    audioOn, specOn, audioOff, specOff, floorDb);
        check(audioOn - audioOff > 15.0, "switching the voice station off removes it from the audio");
        check(specOn - specOff > 20.0, "switching the voice station off removes it from the spectrum");
        check(specOff - floorDb < 15.0, "...leaving the noise floor there");
    }

    // ---- click-tune: the CW station, heard at the pitch -----------------
    {
        Rig r;
        r.src.setNoiseEnabled(QStringLiteral("white"), true);
        r.src.setNoiseLevel(QStringLiteral("white"), -45.0);
        r.src.setNoiseEnabled(QStringLiteral("cw"), true);
        const double cwHz = kCenterHz - 20000.0;
        r.src.sceneForTest().setStationHz(C::Cw, cwHz);
        r.src.setMode(QStringLiteral("CW"));
        r.src.setFilter(-250, 250);
        r.src.setVfoMhz(cwHz / 1e6);
        r.run(120, 1200);
        const double pitchDb = toneDb(r.cap.audio, SimSignalSource::kCwPitchHz);
        const double offDb = toneDb(r.cap.audio, SimSignalSource::kCwPitchHz + 300.0);
        std::printf("tuned to the CW station: %.1f dB at the pitch, %.1f dB 300 Hz away, dominant %.0f Hz\n",
                    pitchDb, offDb, dominantHz(r.cap.audio));
        check(pitchDb - offDb > 20.0, "tuning onto the CW station hears it at the CW pitch");
    }

    // ---- cost: the default scene, generator and receiver, 10 s of signal --
    {
        SimSignalSource src;   // the out-of-the-box band, FT8 included
        src.setVfoMhz(14.100);
        src.runFramesForTest(10);
        int rows = 0;
        QObject::connect(&src, &SimSignalSource::spectrumFrameReady,
                         [&rows](int, quint64, const QByteArray&) { ++rows; });
        constexpr int kFrames = IqBandScene::kSampleRateHz * 10 / SimSignalSource::kIqPerFrame;
        QElapsedTimer total;
        total.start();
        src.runFramesForTest(kFrames);
        const double totalMs = total.nsecsElapsed() / 1e6;
        std::vector<std::complex<float>> buf(SimSignalSource::kIqPerFrame);
        QElapsedTimer gen;
        gen.start();
        for (int i = 0; i < kFrames; ++i)
            src.sceneForTest().fill(buf.data(), buf.size());
        const double genMs = gen.nsecsElapsed() / 1e6;
        std::printf("cost per second of signal: %.1f ms total (generator %.1f ms, receiver %.1f ms)"
                    " = %.1f%% of one core; %d rows (wall-clock rate cap not reached in a burst)\n",
                    totalMs / 10.0, genMs / 10.0, (totalMs - genMs) / 10.0, totalMs / 100.0, rows);
    }

    std::printf("%s (%d failure%s)\n", g_failures ? "FAILED" : "ALL PASSED", g_failures,
                g_failures == 1 ? "" : "s");
    return g_failures ? 1 : 0;
}
