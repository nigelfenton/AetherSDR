#pragma once

#include "core/backends/iqfile/IqGapTracker.h"
#include "core/backends/iqfile/IqRecordingWriter.h"

#include <QByteArray>
#include <QElapsedTimer>
#include <QObject>
#include <QString>
#include <QVariantMap>

namespace AetherSDR::iqfile {

// Records one DAX IQ channel to disk (#4600). A passive consumer: it writes the
// packets of a stream something else started (TCI IQ, the DAX IQ applet) and
// never commands the radio. Lives on its own thread; every slot is invoked
// queued. The file opens at the first packet of the armed channel, so the rate
// is the stream's own.
class IqRecorder : public QObject {
    Q_OBJECT

public:
    explicit IqRecorder(QObject* parent = nullptr) : QObject(parent) {}

public slots:
    void start(const QString& cf32Path, int channel, double centreHz, const QString& source);
    void stop();
    // The channel's stream ended or left its pan. Closes an open take: a restarted
    // stream's counts run on, so the pause could not be measured.
    void streamStopped();
    void setCentre(double centreHz);
    void setTransmitting(bool keyed);
    void setLevel(double dbm, double loHz, double hiHz);
    void feed(int channel, const QByteArray& payload, int sampleRate, int packetCount, qint64 radioNs);

signals:
    // keys: state ("idle" | "waiting" | "recording"), file, channel, rateHz,
    // seconds, bytes, gapsMeasured, gapsExact, gaps, gapSeconds (of the running or last
    // take), error (empty unless the last take stopped on a fault)
    void statusChanged(const QVariantMap& status);

private:
    void emitStatus();
    void stopWithError(const QString& error);

    IqRecordingWriter m_writer;
    IqGapTracker m_gapTracker;
    QString m_path;
    QString m_source;
    QString m_error;
    QElapsedTimer m_statusClock;
    QElapsedTimer m_diskClock;
    double m_centreHz = 0.0;
    int m_channel = 0;
    int m_rateHz = 0;
    double m_lastSeconds = 0.0;
    qint64 m_lastBytes = 0;
    bool m_armed = false;
    bool m_keyed = false;
};

}  // namespace AetherSDR::iqfile
