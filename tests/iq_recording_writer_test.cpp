// IqRecordingWriter (#4600): a take written by the in-app recorder reads back through
// IqRecordingReader unchanged, gaps included. Socket-free; files go to a temporary folder.
// Inputs are CONSTRUCTED (sample values, centres, times, which packets are lost) and exercise
// the layout and arithmetic only, except the packet stamps marked MEASURED.

#include "core/backends/iqfile/IqGapTracker.h"
#include "core/backends/iqfile/IqRecorder.h"
#include "core/backends/iqfile/IqRecordingReader.h"
#include "core/backends/iqfile/IqRecordingWriter.h"

#include <QDateTime>
#include <QFile>
#include <QTemporaryDir>
#include <QtEndian>

#include <cmath>
#include <complex>
#include <cstdio>
#include <vector>

using namespace AetherSDR::iqfile;
using Kind = IqRecordingReader::Event::Kind;

namespace {

int failures = 0;

void check(bool ok, const char* what)
{
    std::printf("[%s] %s\n", ok ? " OK " : "FAIL", what);
    if (!ok) { ++failures; }
}

// CONSTRUCTED: n frames of little-endian float32 I,Q at int16 scale; frame k = (base + k, -(base + k)).
QByteArray packet(int n, float base)
{
    QByteArray b(n * 8, Qt::Uninitialized);
    for (int k = 0; k < n; ++k) {
        qToLittleEndian<float>(base + float(k), b.data() + k * 8);
        qToLittleEndian<float>(-(base + float(k)), b.data() + k * 8 + 4);
    }
    return b;
}

// MEASURED: the count and radio time (ns) of DAX IQ packets from a FLEX-8400, captured with
// tcpdump on the Linux box, 2026-12-26 20:48:56Z (48 kHz) and 20:58:59Z (just after a change
// from 48 to 96 kHz: still 3.667 ms apart, counts running on). 176 frames each.
struct Stamp { int count; int64_t ns; };
const Stamp kMeasured48k[] = {{1, 1798318136516202616}, {2, 1798318136519869282},
                              {3, 1798318136523535949}, {4, 1798318136527202616}};
const Stamp kMeasuredRateChange[] = {{7, 1798318739220869274}, {8, 1798318739224535941},
                                     {9, 1798318739228202608}, {10, 1798318739231869274}};

void checkGapTracker()
{
    constexpr int64_t kFrames = 176;
    IqGapTracker t;
    int64_t missing = 0;
    for (const Stamp& s : kMeasured48k) { missing += t.next(s.count, s.ns, kFrames, 48000).missingFrames; }
    check(missing == 0, "gap tracker: real packets in a row -> no gap");

    t.reset();
    missing = 0;
    for (const Stamp& s : kMeasuredRateChange) { missing += t.next(s.count, s.ns, kFrames, 96000).missingFrames; }
    check(missing == 0, "gap tracker: real packets after a rate change, spaced wide but counted in a row -> no gap");

    // CONSTRUCTED holes from here: packet n carries count n & 15 and time base + n packets.
    const auto at = [](int n) { return Stamp{(n + 1) & 15, kMeasured48k[0].ns + int64_t(n) * 11'000'000 / 3}; };
    const auto feed = [&](int n) { const Stamp s = at(n); return t.next(s.count, s.ns, kFrames, 48000); };
    for (const int lost : {1, 13, 16, 93}) {
        t.reset();
        feed(0);
        const auto step = feed(1 + lost);
        check(step.missingFrames == lost * kFrames && step.exact && feed(2 + lost).missingFrames == 0,
              "gap tracker: 1, 13, 16 and 93 lost packets -> the exact length, counted once");
    }
    t.reset();
    feed(0);
    feed(2);
    const auto late = feed(1);
    check(late.late && late.missingFrames == 0 && feed(3).missingFrames == 0 && feed(3).late,
          "gap tracker: a late or repeated packet is refused and opens no second gap");

    t.reset();
    t.next(3, -1, kFrames, 48000);
    const auto untimed = t.next(9, -1, kFrames, 48000);
    check(untimed.missingFrames == 5 * kFrames && !untimed.exact,
          "gap tracker: no radio time -> the count's minimum, marked as not exact");

    // The radio's clock is set back 3520 s and then forward: counts run on, so nothing is lost.
    // 3520 s = 960000 packets, a multiple of 16, so the count alone cannot refuse it.
    t.reset();
    t.next(3, at(2).ns, kFrames, 48000);
    const auto back = t.next(4, at(2).ns - 3'520'000'000'000, kFrames, 48000);
    const auto forward = t.next(5, at(3).ns, kFrames, 48000);   // 960000 packets "missing"
    check(!back.late && back.missingFrames == 0 && !forward.late && forward.missingFrames == 0,
          "gap tracker: a clock set back or forward is not a gap");
}

// A take with two gaps reads back with its timeline: 100 frames, 30 lost, 50 frames, 20 lost, 10 frames.
void checkGapsInTake(const QString& path, const QDateTime& start)
{
    QString error;
    {
        IqRecordingWriter w;
        check(w.open(path, 48000.0, 7095000.0, start, QStringLiteral("test"), &error), "gap take created");
        w.setGapsMeasured(true);
        w.write(packet(100, 0.0f));
        w.gap(0, true);                            // nothing missing: no line
        w.gap(30, true);
        w.write(packet(50, 0.0f));
        w.gap(20, true);
        w.write(packet(10, 0.0f));
        w.close();
        check(w.gaps() == 2 && w.gapFrames() == 50, "the writer keeps its gap counts after the close");
    }
    QFile meta(path + QStringLiteral(".meta"));
    const QByteArray m = meta.open(QIODevice::ReadOnly | QIODevice::Text) ? meta.readAll() : QByteArray();
    check(m.contains("gaps: 2 (50 frames)\n") && m.contains("gap_lengths: exact\n"), "meta: gap total and exact lengths");

    IqRecordingReader r;
    check(r.open(path, &error) && r.gapCount() == 2 && r.gapFrames() == 50
              && r.gapLengths() == IqRecordingReader::GapLengths::Exact,
          "the reader reports the gaps");
    check(r.frameCount() == 160 && r.timelineFrames() == 210 && std::abs(r.durationSeconds() - 210.0 / 48000.0) < 1e-12,
          "file frames unchanged; the duration includes the gaps");
    check(r.timelineOf(99) == 99 && r.timelineOf(100) == 130 && r.timelineOf(149) == 179 && r.timelineOf(150) == 200,
          "timelineOf: frames after a gap move back by its length");
    check(r.frameAtTimeline(99) == 99 && r.frameAtTimeline(100) == 100 && r.frameAtTimeline(129) == 100
              && r.frameAtTimeline(130) == 100 && r.frameAtTimeline(131) == 101 && r.frameAtTimeline(200) == 150
              && r.frameAtTimeline(9999) == 160,
          "frameAtTimeline: inside a gap -> the first frame after it; past the end -> the end");
}

// The recorder around the writer: the first packet opens the take, a hole becomes a gap
// line, and a stopped stream closes the take so a restarted one cannot run on in it.
void checkRecorder(const QString& path)
{
    IqRecorder recorder;
    QVariantMap status;
    QObject::connect(&recorder, &IqRecorder::statusChanged, &recorder, [&](const QVariantMap& s) { status = s; });
    const auto feed = [&](int n) {
        recorder.feed(1, packet(176, 0.0f), 48000, (n + 1) & 15, kMeasured48k[0].ns + int64_t(n) * 11'000'000 / 3);
    };
    recorder.start(path, 1, 7095000.0, QStringLiteral("test"));
    recorder.streamStopped();
    check(status.value("state").toString() == QLatin1String("waiting"),
          "recorder: a stream that has not started yet leaves it waiting");
    feed(0);
    feed(4);
    feed(2);                                       // late: its place is marked, so it is not written
    feed(5);
    recorder.streamStopped();
    check(status.value("state").toString() == QLatin1String("idle") && !status.value("error").toString().isEmpty()
              && status.value("gaps").toInt() == 1 && status.value("gapsMeasured").toBool()
              && std::abs(status.value("gapSeconds").toDouble() - 3 * 176 / 48000.0) < 1e-12,
          "recorder: a stopped stream closes the take with a reason and its gaps");
    feed(6);
    IqRecordingReader r;
    QString error;
    check(r.open(path, &error) && r.frameCount() == 3 * 176 && r.gapFrames() == 3 * 176 && r.timelineOf(176) == 4 * 176,
          "recorder: three packets written, the hole marked where it was, nothing after the stop");
}

}  // namespace

int main()
{
    QTemporaryDir dir;
    if (!dir.isValid()) { std::printf("no temporary folder\n"); return 1; }
    const QString path = dir.filePath(QStringLiteral("take.cf32"));
    const QDateTime start = QDateTime::fromString(QStringLiteral("2026-12-02T02:00:01.250Z"), Qt::ISODateWithMs);

    {
        IqRecordingWriter w;
        QString error;
        check(w.open(path, 48000.0, 7095000.0, start, QStringLiteral("test"), &error), "open creates the take");
        check(w.write(packet(100, 1000.0f)), "first packet written");
        w.centre(7095000.0);                       // same centre: no event
        w.centre(7096500.0);                       // retune at frame 100
        w.tx(true);                                // keyed at frame 100
        QByteArray partial = packet(50, 2000.0f);
        partial.append("\x01\x02\x03", 3);         // a partial frame must be dropped
        check(w.write(partial), "second packet written");
        w.tx(false);                               // unkeyed at frame 150
        check(w.frames() == 150, "150 whole frames counted");
        w.close();
    }
    check(QFile(path).size() == 150 * 8, "the .cf32 holds whole frames only (1200 bytes)");

    IqRecordingReader r;
    QString error;
    check(r.open(path, &error), "the reader opens the written take");
    check(r.sampleRateHz() == 48000.0, "rate_hz read back");
    check(r.frameCount() == 150, "frame count = whole frames written (partial dropped)");
    check(r.startUtc() == QStringLiteral("2026-12-02T02:00:01.250Z"), "start_utc read back");
    check(r.centreAt(0) == 7095000.0 && r.centreAt(99) == 7095000.0, "start centre in force before the retune");
    check(r.centreAt(100) == 7096500.0, "retune in force from frame 100");

    int centres = 0, txOn = 0, txOff = 0;
    for (const auto& e : r.events()) {
        if (e.kind == Kind::Centre) { ++centres; }
        if (e.kind == Kind::Tx && e.value == 1.0 && e.frame == 100) { ++txOn; }
        if (e.kind == Kind::Tx && e.value == 0.0 && e.frame == 150) { ++txOff; }
    }
    check(centres == 2, "two centre events (start + one retune; the repeat is not written)");
    check(txOn == 1 && txOff == 1, "tx 1 at frame 100 and tx 0 at frame 150");

    std::vector<std::complex<float>> s(150);
    check(r.read(s.data(), s.size()) == 150, "all frames read");
    check(std::abs(s[0].real() - 1000.0f / 32768.0f) < 1e-7f && std::abs(s[0].imag() + 1000.0f / 32768.0f) < 1e-7f,
          "frame 0 = the bytes written, scaled by the reader");
    check(std::abs(s[149].real() - 2049.0f / 32768.0f) < 1e-7f, "frame 149 = last whole frame of packet 2");

    QFile meta(path + QStringLiteral(".meta"));
    meta.open(QIODevice::ReadOnly | QIODevice::Text);   // Text: the writer writes it as text (CRLF on Windows)
    const QByteArray m = meta.readAll();
    check(m.contains("frames: 150\n") && m.contains("events: complete\n") && m.contains("tx_edges: 2\n"),
          "meta rewritten at close with frames, complete and tx edges");

    {
        IqRecordingWriter again;
        QString why;
        check(!again.open(path, 48000.0, 7095000.0, start, QStringLiteral("test"), &why), "an existing take is never overwritten");
        check(QFile(path).size() == 150 * 8, "the existing take is untouched");
    }

    {
        IqRecordingWriter unmeasured;
        const QString other = dir.filePath(QStringLiteral("unmeasured.cf32"));
        unmeasured.open(other, 48000.0, 7095000.0, start, QStringLiteral("test"), &error);
        unmeasured.write(packet(4, 0.0f));
        unmeasured.close();
        IqRecordingReader u;
        check(u.open(other, &error) && u.gapCount() == 0
                  && u.gapLengths() == IqRecordingReader::GapLengths::NotMeasured,
              "a take whose gaps were not measured does not read as whole");
    }
    {
        IqRecordingWriter atLeast;
        const QString other = dir.filePath(QStringLiteral("minimum.cf32"));
        atLeast.open(other, 48000.0, 7095000.0, start, QStringLiteral("test"), &error);
        atLeast.setGapsMeasured(true);
        atLeast.write(packet(4, 0.0f));
        atLeast.gap(5, false);
        atLeast.write(packet(4, 0.0f));
        atLeast.gap(5, true);
        atLeast.write(packet(4, 0.0f));
        atLeast.close();
        IqRecordingReader u;
        check(u.open(other, &error) && u.gapFrames() == 10 && u.gapLengths() == IqRecordingReader::GapLengths::Minimum,
              "one gap of unsure length makes the take's total a minimum");
    }
    checkRecorder(dir.filePath(QStringLiteral("recorder.cf32")));
    checkGapTracker();
    checkGapsInTake(dir.filePath(QStringLiteral("gaps.cf32")), start);

    std::printf("%s (%d failures)\n", failures ? "FAILED" : "PASSED", failures);
    // Level reference (the slice S-meter over the take). CONSTRUCTED readings.
    {
        const QString lp = dir.filePath(QStringLiteral("level.cf32"));
        IqRecordingWriter w;
        check(w.open(lp, 192000.0, 7080000.0, start, QStringLiteral("test")), "level take opens");
        w.write(packet(10, 1.0f));
        w.level(-80.0, 7074150.0, 7077000.0);
        w.level(-90.0, 7074150.0, 7077000.0);      // power mean of -80 and -90 = -82.6 dBm
        w.tx(true);
        w.level(+10.0, 7074150.0, 7077000.0);      // keyed: not counted
        w.tx(false);
        w.close();
        QFile f(lp + QStringLiteral(".meta"));
        f.open(QIODevice::ReadOnly | QIODevice::Text);   // the meta is written in text mode: CRLF on Windows
        const QByteArray m = f.readAll();
        check(m.contains("level_ref_dbm: -82.6\n"), "level_ref_dbm is the POWER mean, keyed readings excluded");
        check(m.contains("level_ref_band_hz: 7074150 7077000\n") && m.contains("level_ref_readings: 2\n"),
              "level_ref_band_hz and the reading count are written");
        IqRecordingReader r;
        check(r.open(lp), "level take reads back");
        const auto ref = r.levelRef();
        check(ref.valid && std::abs(ref.dbm + 82.6) < 1e-9 && ref.loHz == 7074150.0 && ref.hiHz == 7077000.0,
              "the reader parses the level reference");
    }
    {
        const QString lp = dir.filePath(QStringLiteral("moved.cf32"));
        IqRecordingWriter w;
        w.open(lp, 192000.0, 7080000.0, start, QStringLiteral("test"));
        w.write(packet(10, 1.0f));
        w.level(-80.0, 7074150.0, 7077000.0);
        w.level(-80.0, 7100150.0, 7103000.0);      // the slice moved: no single band
        w.close();
        IqRecordingReader r;
        r.open(lp);
        check(!r.levelRef().valid, "a slice that moves mid-take leaves no level reference");
        QFile f(lp + QStringLiteral(".meta"));
        f.open(QIODevice::ReadOnly | QIODevice::Text);   // the meta is written in text mode: CRLF on Windows
        check(f.readAll().contains("level_ref_dbm: none (the slice moved during the take)\n"), "and the meta says why");
    }
    check(!IqRecordingReader::parseLevelRef("rate_hz: 96000\ncenter_hz: 7080000\n").valid,
          "an older take with no level lines has no reference");

    return failures ? 1 : 0;
}
