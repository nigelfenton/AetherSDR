#include "core/backends/iqfile/IqRecordingWriter.h"

#include <cmath>

namespace AetherSDR::iqfile {

bool IqRecordingWriter::open(const QString& cf32Path, double rateHz, double centreHz,
                             const QDateTime& startUtc, const QString& source, QString* error)
{
    close();
    const QString eventsPath = cf32Path + QStringLiteral(".events");
    const QString metaPath = cf32Path + QStringLiteral(".meta");
    if (rateHz <= 0.0 || centreHz <= 0.0) {
        if (error) { *error = QStringLiteral("rate and centre must be positive"); }
        return false;
    }
    for (const QString& p : {cf32Path, eventsPath, metaPath}) {
        if (QFile::exists(p)) {
            if (error) { *error = QStringLiteral("%1 exists; a take is never overwritten").arg(p); }
            return false;
        }
    }
    m_iq.setFileName(cf32Path);
    if (!m_iq.open(QIODevice::WriteOnly | QIODevice::NewOnly)) {
        if (error) { *error = QStringLiteral("cannot create %1").arg(cf32Path); }
        return false;
    }
    m_events.setFileName(eventsPath);
    if (!m_events.open(QIODevice::WriteOnly | QIODevice::NewOnly | QIODevice::Text)) {
        m_iq.close();
        QFile::remove(cf32Path);
        if (error) { *error = QStringLiteral("cannot create %1").arg(eventsPath); }
        return false;
    }
    m_metaPath = metaPath;
    m_source = source;
    m_startUtc = startUtc.toUTC();
    m_rateHz = rateHz;
    m_centreHz = centreHz;
    m_startCentreHz = centreHz;
    m_frames = 0;
    m_txEdges = 0;
    m_gaps = 0;
    m_gapFrames = 0;
    m_gapsExact = true;
    m_gapsMeasured = false;
    m_keyed = false;
    writeEvent(QByteArray("0 centre ") + QByteArray::number(std::llround(centreHz)));
    m_levelSumMw = 0.0;
    m_levelCount = 0;
    m_levelLoHz = m_levelHiHz = 0.0;
    m_levelMoved = false;
    writeMeta(false);
    return true;
}

bool IqRecordingWriter::write(const QByteArray& littleEndianFloats)
{
    if (!isOpen()) { return false; }
    const qint64 frames = littleEndianFloats.size() / kBytesPerFrame;
    const qint64 bytes = frames * kBytesPerFrame;
    if (bytes == 0) { return true; }
    // Payload and file are both little-endian, so the bytes go through unchanged on any host.
    if (m_iq.write(littleEndianFloats.constData(), bytes) != bytes) { return false; }
    m_frames += frames;
    return true;
}

void IqRecordingWriter::centre(double hz)
{
    if (!isOpen() || hz <= 0.0 || std::llround(hz) == std::llround(m_centreHz)) { return; }
    m_centreHz = hz;
    writeEvent(QByteArray::number(qlonglong(m_frames)) + " centre " + QByteArray::number(std::llround(hz)));
}

void IqRecordingWriter::tx(bool keyed)
{
    if (!isOpen() || keyed == m_keyed) { return; }
    m_keyed = keyed;
    ++m_txEdges;
    writeEvent(QByteArray::number(qlonglong(m_frames)) + (keyed ? " tx 1" : " tx 0"));
}

void IqRecordingWriter::gap(int64_t frames, bool exact)
{
    if (!isOpen() || frames <= 0) { return; }
    ++m_gaps;
    m_gapFrames += frames;
    m_gapsExact = m_gapsExact && exact;
    writeEvent(QByteArray::number(qlonglong(m_frames)) + " gap " + QByteArray::number(qlonglong(frames)));
}

void IqRecordingWriter::level(double dbm, double loHz, double hiHz)
{
    if (!isOpen() || m_keyed || m_levelMoved || !(hiHz > loHz) || !std::isfinite(dbm)) { return; }
    if (m_levelCount == 0) {
        m_levelLoHz = loHz;
        m_levelHiHz = hiHz;
    } else if (std::llround(loHz) != std::llround(m_levelLoHz) || std::llround(hiHz) != std::llround(m_levelHiHz)) {
        m_levelMoved = true;   // the slice moved: the readings no longer describe one band
        return;
    }
    m_levelSumMw += std::pow(10.0, dbm / 10.0);
    ++m_levelCount;
}

void IqRecordingWriter::close()
{
    if (!isOpen()) { return; }
    m_iq.flush();
    m_iq.close();
    m_events.close();
    writeMeta(true);
}

void IqRecordingWriter::writeEvent(const QByteArray& line)
{
    m_events.write(line + '\n');
    m_events.flush();
}

void IqRecordingWriter::writeMeta(bool complete)
{
    QFile meta(m_metaPath);
    if (!meta.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) { return; }
    QByteArray t;
    t += "start_utc: " + m_startUtc.toString(Qt::ISODateWithMs).toUtf8() + '\n';
    t += "start_unix_us: " + QByteArray::number(m_startUtc.toMSecsSinceEpoch() * 1000) + '\n';
    t += "source: " + m_source.toUtf8() + '\n';
    t += "device: AetherSDR\n";
    t += "format: cf32 interleaved I,Q — TRUE spectrum orientation (as the radio sent it, no conjugation)\n";
    t += "center_hz: " + QByteArray::number(std::llround(m_startCentreHz)) + '\n';
    t += "rate_hz: " + QByteArray::number(std::llround(m_rateHz)) + '\n';
    t += QByteArray("events: ") + (complete ? "complete" : "recording") + '\n';
    t += "frames: " + QByteArray::number(qlonglong(m_frames)) + '\n';
    t += "duration_s: " + QByteArray::number(seconds(), 'f', 1) + '\n';
    if (m_gapsMeasured) {
        t += "gaps: " + QByteArray::number(m_gaps) + " (" + QByteArray::number(qlonglong(m_gapFrames)) + " frames)\n";
        t += QByteArray("gap_lengths: ") + (m_gapsExact ? "exact" : "minimum") + '\n';
    } else {
        t += "gaps: not measured\n";
    }
    t += "tx_edges: " + QByteArray::number(m_txEdges) + '\n';
    if (m_levelCount > 0 && !m_levelMoved) {
        // The slice S-meter, power-averaged over the take, and the RF passband
        // it measured: a player sets its gain so this band reads this dBm.
        t += "level_ref_dbm: " + QByteArray::number(10.0 * std::log10(m_levelSumMw / double(m_levelCount)), 'f', 1) + '\n';
        t += "level_ref_band_hz: " + QByteArray::number(std::llround(m_levelLoHz)) + ' '
             + QByteArray::number(std::llround(m_levelHiHz)) + '\n';
        t += "level_ref_readings: " + QByteArray::number(qlonglong(m_levelCount)) + '\n';
    } else {
        t += QByteArray("level_ref_dbm: none (") + (m_levelMoved ? "the slice moved during the take" : "no S-meter readings") + ")\n";
    }
    meta.write(t);
}

}  // namespace AetherSDR::iqfile
