#include "core/backends/iqfile/IqRecorder.h"

#include <QDateTime>
#include <QFileInfo>
#include <QStorageInfo>

namespace AetherSDR::iqfile {

namespace {
// Stop before the disk is full: a full disk mid-take loses the end of the file.
constexpr qint64 kStopBelowBytes = 512LL * 1024 * 1024;
}

void IqRecorder::start(const QString& cf32Path, int channel, double centreHz, const QString& source)
{
    if (m_armed) { return; }
    m_path = cf32Path;
    m_channel = channel;
    m_centreHz = centreHz;
    m_source = source;
    m_error.clear();
    m_rateHz = 0;
    m_lastSeconds = 0.0;
    m_lastBytes = 0;
    m_armed = true;
    emitStatus();
}

void IqRecorder::stop()
{
    const bool wasOpen = m_writer.isOpen();
    m_armed = false;
    if (wasOpen) {
        m_lastSeconds = m_writer.seconds();
        m_lastBytes = m_writer.frames() * IqRecordingWriter::kBytesPerFrame;
        m_writer.close();
    }
    emitStatus();
}

void IqRecorder::streamStopped()
{
    if (m_writer.isOpen()) { stopWithError(QStringLiteral("the IQ stream stopped; take closed")); }
}

void IqRecorder::stopWithError(const QString& error)
{
    m_error = error;
    stop();
}

void IqRecorder::setLevel(double dbm, double loHz, double hiHz)
{
    m_writer.level(dbm, loHz, hiHz);
}

void IqRecorder::setCentre(double centreHz)
{
    m_centreHz = centreHz;
    m_writer.centre(centreHz);
}

void IqRecorder::setTransmitting(bool keyed)
{
    m_keyed = keyed;
    m_writer.tx(keyed);
}

void IqRecorder::feed(int channel, const QByteArray& payload, int sampleRate, int packetCount, qint64 radioNs)
{
    if (!m_armed || channel != m_channel) { return; }
    if (!m_writer.isOpen()) {
        QString error;
        if (!m_writer.open(m_path, sampleRate, m_centreHz, QDateTime::currentDateTimeUtc(), m_source, &error)) {
            stopWithError(error);
            return;
        }
        m_rateHz = sampleRate;
        m_gapTracker.reset();
        m_writer.setGapsMeasured(true);
        if (m_keyed) { m_writer.tx(true); }
        m_statusClock.start();
        m_diskClock.start();
        emitStatus();
    }
    if (sampleRate != m_rateHz) {
        stopWithError(QStringLiteral("the stream's rate changed (%1 → %2 Hz); take closed").arg(m_rateHz).arg(sampleRate));
        return;
    }
    const IqGapTracker::Step step = m_gapTracker.next(
        packetCount, radioNs, payload.size() / IqRecordingWriter::kBytesPerFrame, sampleRate);
    if (step.late) { return; }   // its place is already marked as missing
    m_writer.gap(step.missingFrames, step.exact);
    if (!m_writer.write(payload)) {
        stopWithError(QStringLiteral("write failed: %1").arg(m_path));
        return;
    }
    if (m_diskClock.elapsed() >= 10000) {
        m_diskClock.restart();
        const QStorageInfo disk(QFileInfo(m_path).absolutePath());
        if (disk.isValid() && disk.bytesAvailable() < kStopBelowBytes) {
            stopWithError(QStringLiteral("disk almost full; take closed"));
            return;
        }
    }
    if (m_statusClock.elapsed() >= 500) {
        m_statusClock.restart();
        emitStatus();
    }
}

void IqRecorder::emitStatus()
{
    QVariantMap s;
    const bool open = m_writer.isOpen();
    s.insert(QStringLiteral("state"), open ? QStringLiteral("recording")
                                           : (m_armed ? QStringLiteral("waiting") : QStringLiteral("idle")));
    s.insert(QStringLiteral("file"), m_path);
    s.insert(QStringLiteral("channel"), m_channel);
    s.insert(QStringLiteral("rateHz"), m_rateHz);
    s.insert(QStringLiteral("seconds"), open ? m_writer.seconds() : m_lastSeconds);
    s.insert(QStringLiteral("bytes"), open ? m_writer.frames() * IqRecordingWriter::kBytesPerFrame : m_lastBytes);
    // The writer keeps the last take's counts after its close.
    s.insert(QStringLiteral("gapsMeasured"), m_writer.gapsMeasured());
    s.insert(QStringLiteral("gapsExact"), m_writer.gapsExact());
    s.insert(QStringLiteral("gaps"), m_writer.gaps());
    s.insert(QStringLiteral("gapSeconds"), m_rateHz > 0 ? double(m_writer.gapFrames()) / m_rateHz : 0.0);
    s.insert(QStringLiteral("error"), m_error);
    emit statusChanged(s);
}

}  // namespace AetherSDR::iqfile
