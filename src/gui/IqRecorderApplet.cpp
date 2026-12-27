#include "IqRecorderApplet.h"
#include "IqGapSummary.h"

#include "core/backends/iqfile/IqRecorder.h"
#include "models/DaxIqModel.h"
#include "models/MeterModel.h"
#include "models/PanadapterModel.h"
#include "models/RadioModel.h"
#include "models/SliceModel.h"
#include "models/TransmitModel.h"

#include <QDateTime>
#include <QDir>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QStandardPaths>
#include <QStorageInfo>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

namespace AetherSDR {

namespace {
constexpr qint64 kStartNeedsBytes = 1024LL * 1024 * 1024;
}

IqRecorderApplet::IqRecorderApplet(QWidget* parent) : QWidget(parent)
{
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(8, 8, 8, 8);
    root->setSpacing(6);

    m_file = new QLabel(this);
    m_file->setAccessibleName(tr("IQ recorder file"));
    m_file->setWordWrap(true);
    root->addWidget(m_file);

    auto* row = new QHBoxLayout;
    m_record = new QPushButton(tr("Record"), this);
    m_record->setAccessibleName(tr("IQ recorder record or stop"));
    m_record->setToolTip(tr("Record the pan's DAX IQ stream to a file"));
    row->addWidget(m_record);
    m_time = new QLabel(QStringLiteral("0:00"), this);
    m_time->setAccessibleName(tr("IQ recorder time"));
    row->addWidget(m_time, 1);
    root->addLayout(row);

    m_info = new QLabel(this);
    m_info->setAccessibleName(tr("IQ recorder status"));
    m_info->setWordWrap(true);
    root->addWidget(m_info);

    m_recorder = new iqfile::IqRecorder;
    m_recorder->moveToThread(&m_thread);
    connect(&m_thread, &QThread::finished, m_recorder, &QObject::deleteLater);
    connect(m_recorder, &iqfile::IqRecorder::statusChanged, this, &IqRecorderApplet::acceptStatus);
    m_thread.setObjectName(QStringLiteral("IqRecorder"));
    m_thread.start();

    connect(m_record, &QPushButton::clicked, this, &IqRecorderApplet::toggle);
    m_file->setText(tr("Folder: %1").arg(recordFolder()));
    m_info->setText(tr("Needs a DAX IQ stream on a pan (TCI IQ or the DAX IQ applet)"));
}

IqRecorderApplet::~IqRecorderApplet()
{
    dropBindings();
    // Close the take cleanly before the thread goes: the meta's frame count is written at close.
    QMetaObject::invokeMethod(m_recorder, "stop", Qt::BlockingQueuedConnection);
    m_thread.quit();
    m_thread.wait();
}

QString IqRecorderApplet::recordFolder()
{
    const QString env = qEnvironmentVariable("AETHER_IQ_RECORD_DIR");
    if (!env.isEmpty()) { return QDir::cleanPath(env); }
    return QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation) + QStringLiteral("/iq-recordings");
}

void IqRecorderApplet::setRadioModel(RadioModel* model)
{
    m_model = model;
    if (m_model) {
        connect(m_model, &RadioModel::capabilitiesChanged, this, [this](bool connected, const RadioCapabilities&) {
            if (!connected && m_state != QLatin1String("idle")) { stopRecording(); }
        });
    }
}

void IqRecorderApplet::toggle()
{
    if (m_state == QLatin1String("idle")) {
        startRecording();
    } else {
        stopRecording();
    }
}

void IqRecorderApplet::startRecording()
{
    if (!m_model || !m_model->isConnected()) {
        m_info->setText(tr("Not connected to a radio"));
        return;
    }
    // The pan carrying a DAX IQ channel; the lowest channel when several do.
    PanadapterModel* pan = nullptr;
    for (PanadapterModel* p : m_model->panadapters()) {
        if (p && p->daxiqChannel() > 0 && (!pan || p->daxiqChannel() < pan->daxiqChannel())) { pan = p; }
    }
    if (!pan) {
        m_info->setText(tr("No pan is sending DAX IQ. Start TCI IQ (e.g. skimmer-iq-record) or turn on a DAX IQ channel first."));
        return;
    }
    const QString folder = recordFolder();
    if (!QDir().mkpath(folder)) {
        m_info->setText(tr("Cannot create %1").arg(folder));
        return;
    }
    const QStorageInfo disk(folder);
    if (disk.isValid() && disk.bytesAvailable() < kStartNeedsBytes) {
        m_info->setText(tr("Less than 1 GB free in %1").arg(folder));
        return;
    }
    const double centreHz = pan->centerMhz() * 1e6;
    const QString name = QStringLiteral("aethersdr-iq-%1-%2Z.cf32")
                             .arg(std::llround(centreHz))
                             .arg(QDateTime::currentDateTimeUtc().toString(QStringLiteral("yyyyMMdd'T'HHmmss")));
    const QString path = QDir(folder).filePath(name);
    const int channel = pan->daxiqChannel();
    const QString source = QStringLiteral("AetherSDR in-app recorder, DAX IQ channel %1, pan %2").arg(channel).arg(pan->panId());

    dropBindings();
    m_centreConnection = connect(pan, &PanadapterModel::infoChanged, this, [this](double centerMhz, double) {
        QMetaObject::invokeMethod(m_recorder, "setCentre", Qt::QueuedConnection, Q_ARG(double, centerMhz * 1e6));
    });
    m_txConnection = connect(&m_model->transmitModel(), &TransmitModel::transmittingChanged, this, [this](bool tx) {
        QMetaObject::invokeMethod(m_recorder, "setTransmitting", Qt::QueuedConnection, Q_ARG(bool, tx));
    });
    // Turned off, unlinked from this pan or moved to another one.
    m_streamConnection = connect(&m_model->daxIqModel(), &DaxIqModel::streamChanged, this,
        [this, channel, panId = pan->panId().toUInt(nullptr, 0)](int changed) {
            if (changed != channel) { return; }
            const DaxIqModel::IqStream& stream = m_model->daxIqModel().stream(channel);
            if (!stream.exists || stream.panId.toUInt(nullptr, 0) != panId) {
                QMetaObject::invokeMethod(m_recorder, "streamStopped", Qt::QueuedConnection);
            }
        });
    QMetaObject::invokeMethod(m_recorder, "setTransmitting", Qt::QueuedConnection,
                              Q_ARG(bool, m_model->transmitModel().isTransmitting()));
    // The level reference: the S-meter of the ACTIVE slice on this pan, with
    // the RF passband it measures, so a player can calibrate the take's level.
    const QString panId = pan->panId();
    m_levelConnection = connect(&m_model->meterModel(), &MeterModel::sLevelChanged, this,
                                [this, panId](int sliceIndex, float dbm) {
        if (!m_model) { return; }
        for (SliceModel* s : m_model->slices()) {
            if (s && s->sliceId() == sliceIndex && s->isActive() && s->panId() == panId) {
                const double rfHz = s->frequency() * 1e6;
                QMetaObject::invokeMethod(m_recorder, "setLevel", Qt::QueuedConnection, Q_ARG(double, double(dbm)),
                                          Q_ARG(double, rfHz + s->filterLow()), Q_ARG(double, rfHz + s->filterHigh()));
                return;
            }
        }
    });
    QMetaObject::invokeMethod(m_recorder, "start", Qt::QueuedConnection, Q_ARG(QString, path),
                              Q_ARG(int, channel), Q_ARG(double, centreHz), Q_ARG(QString, source));
}

void IqRecorderApplet::stopRecording()
{
    dropBindings();
    QMetaObject::invokeMethod(m_recorder, "stop", Qt::QueuedConnection);
}

void IqRecorderApplet::dropBindings()
{
    disconnect(m_centreConnection);
    disconnect(m_txConnection);
    disconnect(m_streamConnection);
    disconnect(m_levelConnection);
}

void IqRecorderApplet::acceptStatus(const QVariantMap& status)
{
    m_state = status.value(QStringLiteral("state")).toString();
    const QString file = QFileInfo(status.value(QStringLiteral("file")).toString()).fileName();
    const double seconds = status.value(QStringLiteral("seconds")).toDouble();
    const double mb = status.value(QStringLiteral("bytes")).toLongLong() / (1024.0 * 1024.0);
    const int rate = status.value(QStringLiteral("rateHz")).toInt();
    const int channel = status.value(QStringLiteral("channel")).toInt();
    const QString error = status.value(QStringLiteral("error")).toString();
    const QString gaps = iqGapSummary(status.value(QStringLiteral("gapsMeasured")).toBool(),
                                      status.value(QStringLiteral("gapsExact")).toBool(),
                                      status.value(QStringLiteral("gaps")).toInt(),
                                      status.value(QStringLiteral("gapSeconds")).toDouble());

    m_record->setText(m_state == QLatin1String("idle") ? tr("Record") : tr("Stop"));
    if (!file.isEmpty()) { m_file->setText(file); }
    m_time->setText(QStringLiteral("%1 · %2 MB").arg(clock(seconds)).arg(mb, 0, 'f', 1));
    if (m_state == QLatin1String("waiting")) {
        m_info->setText(tr("Waiting for DAX IQ on channel %1…").arg(channel));
    } else if (m_state == QLatin1String("recording")) {
        m_info->setText(tr("Recording DAX IQ channel %1 at %2 kHz. %3").arg(channel).arg(rate / 1000.0, 0, 'f', 0).arg(gaps));
    } else if (!error.isEmpty()) {
        m_info->setText(mb > 0.0 ? tr("Stopped: %1. %2").arg(error, gaps) : tr("Stopped: %1").arg(error));
    } else if (!file.isEmpty()) {
        m_info->setText(mb > 0.0 ? tr("Saved in %1. %2").arg(recordFolder(), gaps) : tr("Nothing recorded"));
    }
}

QString IqRecorderApplet::clock(double seconds)
{
    const int s = std::max(0, static_cast<int>(seconds));
    if (s >= 3600) {
        return QStringLiteral("%1:%2:%3").arg(s / 3600).arg((s / 60) % 60, 2, 10, QLatin1Char('0'))
            .arg(s % 60, 2, 10, QLatin1Char('0'));
    }
    return QStringLiteral("%1:%2").arg(s / 60).arg(s % 60, 2, 10, QLatin1Char('0'));
}

}  // namespace AetherSDR
