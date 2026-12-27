// IqRecordingReader (#4600): the .cf32 / .meta / .events layout skimmer-iq-record writes.
// Socket-free; files go to a temporary folder. Inputs marked CONSTRUCTED exercise parsing,
// scaling and seeking only; the two MEASURED texts are a real take's sidecars, verbatim.

#include "core/backends/iqfile/IqRecordingReader.h"

#include <QFile>
#include <QTemporaryDir>
#include <QtEndian>

#include <cmath>
#include <cstdio>
#include <cstring>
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

// MEASURED: ~/.local/share/skimmer-for-linux/fixtures/w1aw-digital-20261118T0155Z.cf32.meta
// (skimmer-iq-record on AetherSDR's TCI IQ, Linux box, 2026-11-18), verbatim.
const char* kMeasuredMeta =
    "start_utc: 2026-11-18T01:56:55.786124Z\n"
    "start_unix_us: 1794967015786124\n"
    "start: 2026-11-17 17:56:55 -0800\n"
    "source: ws://127.0.0.1:50001\n"
    "device: AetherSDR\n"
    "format: cf32 interleaved I,Q — TRUE spectrum orientation (as on the wire, no conjugation)\n"
    "center_hz: 18102500\n"
    "rate_hz: 48000\n"
    "events: complete\n"
    "frames: 96072944\n"
    "duration_s: 2001.5\n"
    "gaps: 0 (0 frames)\n"
    "tx_edges: 4\n";

// MEASURED: the same take's .events file, verbatim (17 m -> 40 m -> 17 m -> 40 m, two keyed spells).
const char* kMeasuredEvents =
    "0 centre 18102500\n"
    "1578896 centre 7095000\n"
    "3398912 tx 1\n"
    "3498528 tx 0\n"
    "3594624 tx 1\n"
    "3625600 tx 0\n"
    "94246944 centre 18102500\n"
    "94655616 centre 7095000\n";

bool writeFile(const QString& path, const QByteArray& bytes)
{
    QFile f(path);
    return f.open(QIODevice::WriteOnly) && f.write(bytes) == bytes.size();
}

// CONSTRUCTED: n frames, frame k = (I, Q) = (k * 1000, -k * 500) in int16 full-scale units.
QByteArray rampFrames(int n)
{
    QByteArray out;
    for (int k = 0; k < n; ++k) {
        const float iq[2] = {float(k) * 1000.0f, -float(k) * 500.0f};
        for (float v : iq) {
            quint32 bits = 0;
            std::memcpy(&bits, &v, sizeof bits);
            const quint32 le = qToLittleEndian(bits);
            out.append(reinterpret_cast<const char*>(&le), sizeof le);
        }
    }
    return out;
}

bool near(float a, float b) { return std::fabs(a - b) < 1e-6f; }

}  // namespace

int main()
{
    // The real sidecars parse to the take's own numbers.
    {
        double rate = 0.0, centre = 0.0;
        QString start, error;
        const bool ok = IqRecordingReader::parseMeta(kMeasuredMeta, &rate, &centre, &start, &error);
        check(ok && rate == 48000.0 && centre == 18102500.0 && start == "2026-11-18T01:56:55.786124Z",
              "meta: rate, centre and start time of a real take");
        const auto ev = IqRecordingReader::parseEvents(kMeasuredEvents, centre);
        check(ev.size() == 8 && ev[1].kind == Kind::Centre && ev[1].value == 7095000.0
                  && ev[2].kind == Kind::Tx && ev[2].value == 1.0 && ev[7].frame == 94655616,
              "events: a real take's retunes and keyed spells, in order");
    }

    // A required meta key missing refuses the take.
    {
        double rate = 0.0, centre = 0.0;
        QString start, error;
        check(!IqRecordingReader::parseMeta("center_hz: 7095000\n", &rate, &centre, &start, &error)
                  && !error.isEmpty(),
              "meta: no rate_hz -> refused with a reason");
    }

    // CONSTRUCTED events: a centre at frame 0 is supplied from the meta when the file has none.
    {
        const auto ev = IqRecordingReader::parseEvents("5 centre 7000000\n3 gap 2\nnonsense\n9 closed\n", 14000000.0);
        check(ev.size() == 4 && ev[0].frame == 0 && ev[0].kind == Kind::Centre && ev[0].value == 14000000.0
                  && ev[1].kind == Kind::Gap && ev[1].frame == 3 && ev[3].kind == Kind::Closed,
              "events: start centre added, lines sorted, unknown lines skipped");
    }

    QTemporaryDir dir;
    const QString take = dir.filePath(QStringLiteral("take.cf32"));
    check(writeFile(take, rampFrames(10))
              && writeFile(take + ".meta", "rate_hz: 48000\ncenter_hz: 14000000\nstart_utc: X\n")
              && writeFile(take + ".events", "0 centre 14000000\n5 centre 14001000\n10 gap 7\n"),
          "setup: a 10-frame take written to a temporary folder");

    IqRecordingReader r;
    QString error;
    check(r.open(take, &error) && r.frameCount() == 10 && r.sampleRateHz() == 48000.0
              && std::fabs(r.durationSeconds() - 10.0 / 48000.0) < 1e-12,
          "open: frame count from the file size, duration from the rate; a gap after the last frame is not counted");

    {
        std::vector<std::complex<float>> buf(4);
        const size_t n = r.read(buf.data(), 4);
        check(n == 4 && near(buf[0].real(), 0.0f) && near(buf[2].real(), 2000.0f / 32768.0f)
                  && near(buf[3].imag(), -1500.0f / 32768.0f) && r.position() == 4,
              "read: int16 full scale -> +/-1, little-endian, position advances");
    }
    {
        std::vector<std::complex<float>> buf(8);
        const bool sought = r.seek(7);
        const size_t n = r.read(buf.data(), 8);
        check(sought && n == 3 && near(buf[0].real(), 7000.0f / 32768.0f) && r.position() == 10
                  && r.read(buf.data(), 8) == 0,
              "seek: frame-addressed; a read past the end returns what is left, then 0");
        check(!r.seek(11) && r.seek(10) && r.seek(0) && r.position() == 0,
              "seek: inside [0, frames] only");
    }
    check(r.centreAt(0) == 14000000.0 && r.centreAt(4) == 14000000.0 && r.centreAt(5) == 14001000.0
              && r.centreAt(9) == 14001000.0,
          "centreAt: the last retune at or before the frame");

    // A take cut off mid-frame: the partial frame is not counted.
    {
        const QString cut = dir.filePath(QStringLiteral("cut.cf32"));
        const bool wrote = writeFile(cut, rampFrames(3).left(3 * 8 - 3))
                           && writeFile(cut + ".meta", "rate_hz: 48000\ncenter_hz: 7000000\n");
        IqRecordingReader c;
        std::vector<std::complex<float>> buf(4);
        check(wrote && c.open(cut) && c.frameCount() == 2 && c.read(buf.data(), 4) == 2 && c.centreAt(1) == 7000000.0,
              "a cut-off take: whole frames only; no .events -> the meta's centre");
    }

    std::printf("%s (%d failures)\n", failures ? "FAIL" : "OK", failures);
    return failures ? 1 : 0;
}
