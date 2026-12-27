#pragma once

#include <QFile>
#include <QString>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace AetherSDR::iqfile {

// A recorded IQ take in the layout skimmer-iq-record writes: <name>.cf32 holds
// little-endian float32 I,Q pairs at int16 full scale in true spectrum
// orientation; <name>.cf32.meta holds "key: value" lines (rate_hz and center_hz
// are required); <name>.cf32.events holds "<frame> <kind> [value]" lines.
// Frames index the file. The timeline is the file with its gaps put back, so a
// timeline position over the rate is the time since the take began.
// Reads are frame-addressed and stream from disk; nothing is loaded whole.
class IqRecordingReader {
public:
    struct Event {
        enum class Kind { Centre, Gap, Tx, Closed };
        int64_t frame = 0;
        Kind kind = Kind::Centre;
        double value = 0.0;   // Centre: Hz · Gap: missing frames · Tx: 1 keyed / 0 unkeyed
    };

    enum class GapLengths { NotMeasured, Minimum, Exact };
    // The meta's optional level reference: the slice S-meter (dBm),
    // power-averaged over the take, and the RF passband it measured.
    struct LevelRef {
        bool valid = false;
        double dbm = 0.0;
        double loHz = 0.0;
        double hiHz = 0.0;
    };

    static constexpr float kFullScale = 32768.0f;
    static constexpr int kBytesPerFrame = 8;

    bool open(const QString& cf32Path, QString* error = nullptr);
    void close();
    bool isOpen() const { return m_file.isOpen(); }

    QString path() const { return m_file.fileName(); }
    double sampleRateHz() const { return m_rateHz; }
    QString startUtc() const { return m_startUtc; }
    int64_t frameCount() const { return m_frames; }
    double durationSeconds() const { return m_rateHz > 0.0 ? double(timelineFrames()) / m_rateHz : 0.0; }
    int gapCount() const { return m_gapCount; }
    int64_t gapFrames() const { return m_gapFrames; }
    GapLengths gapLengths() const { return m_gapLengths; }
    int64_t timelineFrames() const { return m_frames + m_gapFrames; }
    int64_t timelineOf(int64_t frame) const;       // a gap at `frame` counts as before it
    int64_t frameAtTimeline(int64_t position) const;   // inside a gap: the frame after it
    const std::vector<Event>& events() const { return m_events; }
    const LevelRef& levelRef() const { return m_levelRef; }

    // The recorded centre in force at `frame`: the last Centre event at or before it.
    double centreAt(int64_t frame) const;

    bool seek(int64_t frame);
    int64_t position() const { return m_position; }

    // Up to n frames from the position, scaled to +/-1, then the position advances.
    // Returns the number read: fewer than n at the end of the take, 0 after it.
    size_t read(std::complex<float>* out, size_t n);

    // The parsers, separate so they can be checked on text alone.
    static bool parseMeta(const QByteArray& text, double* rateHz, double* centreHz,
                          QString* startUtc, QString* error);
    static std::vector<Event> parseEvents(const QByteArray& text, double startCentreHz);
    static GapLengths parseGapLengths(const QByteArray& metaText);
    static LevelRef parseLevelRef(const QByteArray& text);

private:
    QFile m_file;
    double m_rateHz = 0.0;
    QString m_startUtc;
    int64_t m_frames = 0;
    int64_t m_position = 0;
    int64_t m_gapFrames = 0;
    int m_gapCount = 0;
    GapLengths m_gapLengths = GapLengths::NotMeasured;
    std::vector<Event> m_events;
    LevelRef m_levelRef;
    std::vector<uint32_t> m_raw;
};

}  // namespace AetherSDR::iqfile
