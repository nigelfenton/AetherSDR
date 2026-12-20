// IqRecordingWriter (#4600): a take written by the in-app recorder reads back through
// IqRecordingReader unchanged. Socket-free; files go to a temporary folder. Every input is
// CONSTRUCTED (sample values, centres, times): it exercises the layout and arithmetic only
// and claims nothing about a real stream.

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
    meta.open(QIODevice::ReadOnly);
    const QByteArray m = meta.readAll();
    check(m.contains("frames: 150\n") && m.contains("events: complete\n") && m.contains("tx_edges: 2\n"),
          "meta rewritten at close with frames, complete and tx edges");

    {
        IqRecordingWriter again;
        QString why;
        check(!again.open(path, 48000.0, 7095000.0, start, QStringLiteral("test"), &why), "an existing take is never overwritten");
        check(QFile(path).size() == 150 * 8, "the existing take is untouched");
    }

    std::printf("%s (%d failures)\n", failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}
