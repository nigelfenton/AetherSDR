#pragma once

#include <QByteArray>
#include <QDateTime>
#include <QFile>
#include <QString>

#include <cstdint>

namespace AetherSDR::iqfile {

// Writes a take in the layout IqRecordingReader reads and skimmer-iq-record
// writes: <name>.cf32 = little-endian float32 I,Q pairs exactly as the radio
// sent them (int16 full scale, true spectrum orientation); <name>.cf32.meta =
// "key: value" lines, written at open and rewritten at close; <name>.cf32.events
// = "<frame> centre <hz>", "<frame> tx 1|0" and "<frame> gap <frames>" lines (frames
// the stream lost before that one; the .cf32 does not hold them). Never overwrites a file.
class IqRecordingWriter {
public:
    IqRecordingWriter() = default;
    ~IqRecordingWriter() { close(); }
    IqRecordingWriter(const IqRecordingWriter&) = delete;
    IqRecordingWriter& operator=(const IqRecordingWriter&) = delete;

    static constexpr int kBytesPerFrame = 8;

    bool open(const QString& cf32Path, double rateHz, double centreHz, const QDateTime& startUtc,
              const QString& source, QString* error = nullptr);
    // Whole frames of little-endian float32 I,Q; trailing partial-frame bytes are dropped.
    bool write(const QByteArray& littleEndianFloats);
    void centre(double hz);
    void tx(bool keyed);
    // Frames lost before the next write. exact = false: at least that many.
    void gap(int64_t frames, bool exact);
    void close();

    // Whether the stream lets gaps be seen at all; set before the close.
    void setGapsMeasured(bool measured) { m_gapsMeasured = measured; }
    bool gapsMeasured() const { return m_gapsMeasured; }
    int gaps() const { return m_gaps; }
    int64_t gapFrames() const { return m_gapFrames; }
    bool gapsExact() const { return m_gapsExact; }

    bool isOpen() const { return m_iq.isOpen(); }
    QString path() const { return m_iq.fileName(); }
    int64_t frames() const { return m_frames; }
    double rateHz() const { return m_rateHz; }
    double seconds() const { return m_rateHz > 0.0 ? double(m_frames) / m_rateHz : 0.0; }

private:
    void writeMeta(bool complete);
    void writeEvent(const QByteArray& line);

    QFile m_iq;
    QFile m_events;
    QString m_metaPath;
    QString m_source;
    QDateTime m_startUtc;
    double m_rateHz = 0.0;
    double m_centreHz = 0.0;
    double m_startCentreHz = 0.0;
    int64_t m_frames = 0;
    int64_t m_gapFrames = 0;
    int m_gaps = 0;
    int m_txEdges = 0;
    bool m_gapsMeasured = false;
    bool m_gapsExact = true;
    bool m_keyed = false;
};

}  // namespace AetherSDR::iqfile
