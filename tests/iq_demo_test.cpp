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

    // ---- the phone station talks in overs, like one side of a QSO ---------
    {
        SimSignalSource src;
        auto& scene = src.sceneForTest();
        double talk = 0.0, total = 0.0;
        double shortestOver = 1e9, longestOver = 0.0, shortestPause = 1e9, longestPause = 0.0;
        bool was = scene.voiceGainAt(0.0) > 0.0;
        double since = 0.0;
        constexpr double kStep = 0.05;
        for (double t = kStep; t < 4.0 * 3600.0; t += kStep) {
            const bool now = scene.voiceGainAt(t) > 0.0;
            total += kStep;
            if (now) talk += kStep;
            if (now != was) {
                const double len = t - since;
                if (since > 0.0) {
                    if (was) { shortestOver = std::min(shortestOver, len); longestOver = std::max(longestOver, len); }
                    else { shortestPause = std::min(shortestPause, len); longestPause = std::max(longestPause, len); }
                }
                since = t;
                was = now;
            }
        }
        std::printf("overs over 4 h: talking %.0f%%, overs %.1f-%.1f s, pauses %.1f-%.1f s\n",
                    100.0 * talk / total, shortestOver, longestOver, shortestPause, longestPause);
        check(scene.voiceGainAt(1.0) > 0.99, "the phone station is talking as soon as it is switched on");
        check(shortestOver > 14.5 && longestOver < 30.5, "every over lasts 15-30 s");
        check(shortestPause > 39.5 && longestPause < 100.5, "every pause lasts 40-100 s");
        check(talk / total > 0.18 && talk / total < 0.32, "the station talks about a quarter of the time, like a real one");
    }
    {
        Rig r;
        r.src.setMode(QStringLiteral("USB"));
        r.src.setFilter(100, 2900);
        r.src.setNoiseEnabled(QStringLiteral("voice"), true);
        constexpr int kTwoSeconds = 2 * IqBandScene::kSampleRateHz / SimSignalSource::kIqPerFrame;
        std::vector<double> windows;
        for (int w = 0; w < 70; ++w) {
            r.cap = {};
            r.src.runFramesForTest(kTwoSeconds);
            windows.push_back(rmsDb(r.cap.audio));
        }
        const double talking = *std::max_element(windows.begin(), windows.begin() + 7);
        const double firstOverLow = *std::min_element(windows.begin() + 1, windows.begin() + 7);
        double pauseLow = 0.0;
        int pauseAt = -1;
        for (int w = 7; w < 16; ++w)
            if (windows[w] < talking - 60.0) { pauseLow = windows[w]; pauseAt = w; break; }
        bool resumed = false;
        for (int w = std::max(pauseAt, 0) + 1; w < 70 && pauseAt >= 0; ++w)
            if (windows[w] > talking - 15.0) resumed = true;
        std::printf("overs through the receiver: talking %.1f dB (first 14 s no lower than %.1f), pause %.1f dB at %d s, %s\n",
                    talking, firstOverLow, pauseLow, pauseAt * 2, resumed ? "talking again later" : "never resumed");
        check(firstOverLow > talking - 15.0, "the first over is speech all through (2 s windows)");
        check(pauseAt >= 0, "after 15-30 s the station goes quiet: a pause, not a gap in the clip");
        check(resumed, "...and starts another over before 140 s");
    }

    // ---- the voice stops by 2.1 kHz, as narrow as a real phone station -----
    {
        Rig r;
        r.src.setMode(QStringLiteral("USB"));
        r.src.setFilter(100, 3900);
        r.src.setNoiseEnabled(QStringLiteral("voice"), true);
        r.run(120, 1500);
        auto bandDb = [&](double lo, double hi) {
            double s = 0.0; int n = 0;
            for (double f = lo; f <= hi; f += 25.0) { s += std::pow(10.0, toneDb(r.cap.audio, f) / 10.0); ++n; }
            return 10.0 * std::log10(s / n + 1e-30);
        };
        const double speech = bandDb(500.0, 1500.0);
        const double above = bandDb(2200.0, 2700.0);
        std::printf("voice spectrum: 500-1500 Hz %.1f dB, 2200-2700 Hz %.1f dB (top %.0f Hz)\n",
                    speech, above, IqBandScene::kVoiceHighHz);
        check(above < speech - 30.0, "the phone station carries nothing above 2.2 kHz");
    }

    // ---- the FT8 block sits 12-23 dB over the default floor, like a real one
    {
        Rig r;
        std::vector<std::vector<float>> rows;
        QObject::connect(&r.src, &SimSignalSource::spectrumFrameReady,
                         [&rows](int pan, quint64, const QByteArray& bytes) {
            if (pan != 0) return;
            const auto* p = reinterpret_cast<const float*>(bytes.constData());
            rows.emplace_back(p, p + bytes.size() / static_cast<int>(sizeof(float)));
        });
        r.src.setNoiseEnabled(QStringLiteral("pink"), true);
        r.src.setNoiseLevel(QStringLiteral("pink"), -28.0);   // the default floor
        r.src.setFt8Enabled(true);
        r.src.runFramesForTest(32 * IqBandScene::kSampleRateHz / SimSignalSource::kIqPerFrame);
        const int bins = static_cast<int>(rows.front().size());
        const double hzPerBin = static_cast<double>(IqBandScene::kSampleRateHz) / bins;
        auto binOf = [&](double hz) { return static_cast<int>((hz - kCenterHz) / hzPerBin) + bins / 2; };
        const double dial = r.src.sceneForTest().ft8DialHz();
        auto p90 = [&](int b) {
            std::vector<float> v;
            for (const auto& row : rows) v.push_back(row[b]);
            std::nth_element(v.begin(), v.begin() + v.size() * 9 / 10, v.end());
            return static_cast<double>(v[v.size() * 9 / 10]);
        };
        std::vector<float> all;
        for (const auto& row : rows)
            for (int b = binOf(kCenterHz + 5000.0); b < binOf(kCenterHz + 40000.0); ++b) all.push_back(row[b]);
        std::nth_element(all.begin(), all.begin() + all.size() / 2, all.end());
        const double floorDb = all[all.size() / 2];
        double strongest = -1e9;
        for (int b = binOf(dial + 400.0); b <= binOf(dial + 2400.0); ++b)
            strongest = std::max(strongest, p90(b) - floorDb);
        int linesOver8 = 0;
        for (double a : {520.0, 1040.0, 1530.0, 1890.0, 2210.0}) {
            double best = -1e9;
            for (int b = binOf(dial + a - 20.0); b <= binOf(dial + a + 70.0); ++b)
                best = std::max(best, p90(b) - floorDb);
            if (best > 8.0) ++linesOver8;
        }
        std::printf("FT8 block over 32 s: strongest line %.1f dB over the floor, %d of 5 lines over 8 dB\n",
                    strongest, linesOver8);
        check(strongest > 15.0 && strongest < 27.0, "the strongest FT8 line is about as strong as on the real band");
        check(linesOver8 == 5, "...and every FT8 station still stands clear of the noise");
    }

    // ---- two weak phone stations come and go with the voice channel --------
    {
        Rig r;
        const double bgHz = r.src.sceneForTest().backgroundVoiceHz(1);
        r.src.setMode(QStringLiteral("USB"));
        r.src.setFilter(100, 2900);
        r.src.setNoiseEnabled(QStringLiteral("voice"), true);   // lands on the dial, 14.100
        r.run(120, 750);
        const double mainDb = rmsDb(r.cap.audio);
        r.src.setVfoMhz(bgHz / 1e6);
        r.run(120, 750);
        const double on = rmsDb(r.cap.audio);
        r.src.setNoiseEnabled(QStringLiteral("voice"), false);
        r.run(120, 400);
        const double off = rmsDb(r.cap.audio);
        std::printf("background phone station at %.4f MHz: voice channel on %.1f dB, off %.1f dB;"
                    " the phone station on the dial %.1f dB\n", bgHz / 1e6, on, off, mainDb);
        check(bgHz > kCenterHz + 5000.0 && bgHz < kCenterHz + 45000.0,
              "the background phone station is in the pan, away from the dial");
        check(on > off + 60.0, "tuned to it, it is heard; with the voice channel off it is gone");
        check(on < mainDb - 10.0 && on > mainDb - 30.0, "...and it is weak: 10-30 dB under the phone station on the dial");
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
