#include "core/backends/iqfile/IqRecordingReader.h"

#include <QtEndian>

#include <algorithm>
#include <cstring>

namespace AetherSDR::iqfile {

namespace {
constexpr double kMaxGapFrames = 1e12;   // keeps a damaged .events file inside int64
}

bool IqRecordingReader::parseMeta(const QByteArray& text, double* rateHz, double* centreHz,
                                  QString* startUtc, QString* error)
{
    bool haveRate = false, haveCentre = false;
    for (const QByteArray& raw : text.split('\n')) {
        const int colon = raw.indexOf(':');
        if (colon <= 0) { continue; }
        const QByteArray key = raw.left(colon).trimmed();
        const QByteArray value = raw.mid(colon + 1).trimmed();
        bool ok = false;
        if (key == "rate_hz") {
            const double v = value.toDouble(&ok);
            if (ok && v > 0.0) { *rateHz = v; haveRate = true; }
        } else if (key == "center_hz") {
            const double v = value.toDouble(&ok);
            if (ok && v > 0.0) { *centreHz = v; haveCentre = true; }
        } else if (key == "start_utc") {
            *startUtc = QString::fromUtf8(value);
        }
    }
    if (!haveRate || !haveCentre) {
        if (error) { *error = QStringLiteral("meta needs positive rate_hz and center_hz"); }
        return false;
    }
    return true;
}

std::vector<IqRecordingReader::Event> IqRecordingReader::parseEvents(const QByteArray& text,
                                                                     double startCentreHz)
{
    std::vector<Event> events;
    for (const QByteArray& raw : text.split('\n')) {
        const QList<QByteArray> f = raw.simplified().split(' ');
        if (f.size() < 2) { continue; }
        bool okFrame = false;
        const qlonglong frame = f[0].toLongLong(&okFrame);
        if (!okFrame || frame < 0) { continue; }
        Event e;
        e.frame = frame;
        bool okValue = f.size() >= 3;
        const double value = okValue ? f[2].toDouble(&okValue) : 0.0;
        if (f[1] == "centre" && okValue && value > 0.0) {
            e.kind = Event::Kind::Centre;
        } else if (f[1] == "gap" && okValue && value >= 1.0 && value <= kMaxGapFrames) {
            e.kind = Event::Kind::Gap;
        } else if (f[1] == "tx" && okValue) {
            e.kind = Event::Kind::Tx;
        } else if (f[1] == "closed") {
            e.kind = Event::Kind::Closed;
        } else {
            continue;
        }
        e.value = value;
        events.push_back(e);
    }
    std::stable_sort(events.begin(), events.end(),
                     [](const Event& a, const Event& b) { return a.frame < b.frame; });
    const bool centreAtZero = std::any_of(events.begin(), events.end(), [](const Event& e) {
        return e.frame == 0 && e.kind == Event::Kind::Centre;
    });
    if (!centreAtZero) {
        events.insert(events.begin(), Event{0, Event::Kind::Centre, startCentreHz});
    }
    return events;
}

IqRecordingReader::GapLengths IqRecordingReader::parseGapLengths(const QByteArray& metaText)
{
    // Only a recorder that can see gaps writes this key; "gaps: 0" without it is no proof.
    for (const QByteArray& raw : metaText.split('\n')) {
        const QByteArray line = raw.simplified();
        if (line == "gap_lengths: exact") { return GapLengths::Exact; }
        if (line == "gap_lengths: minimum") { return GapLengths::Minimum; }
    }
    return GapLengths::NotMeasured;
}

int64_t IqRecordingReader::timelineOf(int64_t frame) const
{
    int64_t position = frame;
    for (const Event& e : m_events) {
        if (e.frame > frame) { break; }
        if (e.kind == Event::Kind::Gap) { position += static_cast<int64_t>(e.value); }
    }
    return position;
}

int64_t IqRecordingReader::frameAtTimeline(int64_t position) const
{
    int64_t before = 0;
    for (const Event& e : m_events) {
        if (e.kind != Event::Kind::Gap) { continue; }
        if (position < e.frame + before) { break; }
        before += static_cast<int64_t>(e.value);
        if (position < e.frame + before) { return e.frame; }
    }
    return std::clamp<int64_t>(position - before, 0, m_frames);
}

IqRecordingReader::LevelRef IqRecordingReader::parseLevelRef(const QByteArray& text)
{
    LevelRef ref;
    bool haveDbm = false, haveBand = false;
    for (const QByteArray& raw : text.split('\n')) {
        const int colon = raw.indexOf(':');
        if (colon <= 0) { continue; }
        const QByteArray key = raw.left(colon).trimmed();
        const QByteArray value = raw.mid(colon + 1).trimmed();
        bool ok = false;
        if (key == "level_ref_dbm") {
            ref.dbm = value.toDouble(&ok);   // "none (...)" fails the parse: no reference
            haveDbm = ok;
        } else if (key == "level_ref_band_hz") {
            const QList<QByteArray> parts = value.simplified().split(' ');
            bool okHi = false;
            if (parts.size() == 2) {
                ref.loHz = parts[0].toDouble(&ok);
                ref.hiHz = parts[1].toDouble(&okHi);
            }
            haveBand = ok && okHi && ref.hiHz > ref.loHz;
        }
    }
    ref.valid = haveDbm && haveBand;
    return ref;
}

bool IqRecordingReader::open(const QString& cf32Path, QString* error)
{
    close();
    QFile meta(cf32Path + QStringLiteral(".meta"));
    if (!meta.open(QIODevice::ReadOnly)) {
        if (error) { *error = QStringLiteral("cannot read %1").arg(meta.fileName()); }
        return false;
    }
    double centreHz = 0.0;
    const QByteArray metaText = meta.readAll();
    if (!parseMeta(metaText, &m_rateHz, &centreHz, &m_startUtc, error)) {
        return false;
    }
    m_levelRef = parseLevelRef(metaText);
    m_file.setFileName(cf32Path);
    if (!m_file.open(QIODevice::ReadOnly)) {
        if (error) { *error = QStringLiteral("cannot read %1").arg(cf32Path); }
        return false;
    }
    m_frames = m_file.size() / kBytesPerFrame;
    QFile ev(cf32Path + QStringLiteral(".events"));
    m_events = parseEvents(ev.open(QIODevice::ReadOnly) ? ev.readAll() : QByteArray(), centreHz);
    std::erase_if(m_events, [this](const Event& e) {
        return e.kind == Event::Kind::Gap && (e.frame <= 0 || e.frame >= m_frames);
    });
    for (const Event& e : m_events) {
        if (e.kind != Event::Kind::Gap) { continue; }
        ++m_gapCount;
        m_gapFrames += static_cast<int64_t>(e.value);
    }
    m_gapLengths = parseGapLengths(metaText);
    m_position = 0;
    return true;
}

void IqRecordingReader::close()
{
    m_file.close();
    m_rateHz = 0.0;
    m_startUtc.clear();
    m_frames = 0;
    m_levelRef = LevelRef{};
    m_position = 0;
    m_events.clear();
    m_gapCount = 0;
    m_gapFrames = 0;
    m_gapLengths = GapLengths::NotMeasured;
}

double IqRecordingReader::centreAt(int64_t frame) const
{
    double centre = 0.0;
    for (const Event& e : m_events) {
        if (e.frame > frame) { break; }
        if (e.kind == Event::Kind::Centre) { centre = e.value; }
    }
    return centre;
}

bool IqRecordingReader::seek(int64_t frame)
{
    if (!isOpen() || frame < 0 || frame > m_frames) { return false; }
    if (!m_file.seek(frame * kBytesPerFrame)) { return false; }
    m_position = frame;
    return true;
}

size_t IqRecordingReader::read(std::complex<float>* out, size_t n)
{
    if (!isOpen() || n == 0) { return 0; }
    m_raw.resize(2 * n);
    const qint64 got = m_file.read(reinterpret_cast<char*>(m_raw.data()),
                                   static_cast<qint64>(n) * kBytesPerFrame);
    if (got <= 0) { return 0; }
    const size_t frames = static_cast<size_t>(got / kBytesPerFrame);
    for (size_t k = 0; k < frames; ++k) {
        const quint32 iBits = qFromLittleEndian(m_raw[2 * k]);
        const quint32 qBits = qFromLittleEndian(m_raw[2 * k + 1]);
        float i = 0.0f, q = 0.0f;
        std::memcpy(&i, &iBits, sizeof i);
        std::memcpy(&q, &qBits, sizeof q);
        out[k] = {i / kFullScale, q / kFullScale};
    }
    // A partial frame at the end of a cut-off file is left unread.
    if (got % kBytesPerFrame != 0) { m_file.seek((m_position + frames) * kBytesPerFrame); }
    m_position += static_cast<int64_t>(frames);
    return frames;
}

}  // namespace AetherSDR::iqfile
