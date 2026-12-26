#include "IqPlaybackApplet.h"
#include "IqGapSummary.h"

#include "core/backends/IRadioBackend.h"
#include "models/RadioModel.h"

#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSlider>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

namespace AetherSDR {

namespace {
const QString kNamespace = QStringLiteral("iqfile");
}

IqPlaybackApplet::IqPlaybackApplet(QWidget* parent) : QWidget(parent)
{
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(8, 8, 8, 8);
    root->setSpacing(6);

    m_file = new QLabel(this);
    m_file->setAccessibleName(tr("IQ recording file"));
    m_file->setWordWrap(true);
    root->addWidget(m_file);

    auto* row = new QHBoxLayout;
    m_play = new QPushButton(this);
    m_play->setAccessibleName(tr("IQ playback play or pause"));
    m_play->setToolTip(tr("Pause or resume the recording"));
    row->addWidget(m_play);
    m_time = new QLabel(this);
    m_time->setAccessibleName(tr("IQ playback time"));
    row->addWidget(m_time, 1);
    root->addLayout(row);

    m_position = new QSlider(Qt::Horizontal, this);
    m_position->setAccessibleName(tr("IQ playback position"));
    m_position->setToolTip(tr("Position in the recording, in seconds"));
    root->addWidget(m_position);

    m_gaps = new QLabel(this);
    m_gaps->setAccessibleName(tr("IQ recording gaps"));
    m_gaps->setToolTip(tr("Parts of the stream that never reached the recorder; they play as silence"));
    m_gaps->setWordWrap(true);
    root->addWidget(m_gaps);

    connect(m_play, &QPushButton::clicked, this, [this] {
        if (m_model) {
            m_model->invokeBackendExtension(kNamespace, m_playing ? QStringLiteral("transport.pause")
                                                                  : QStringLiteral("transport.play"));
        }
    });
    // A drag seeks once, on release; a click on the groove or a key seeks at once.
    connect(m_position, &QSlider::sliderReleased, this, [this] { seekTo(m_position->value()); });
    connect(m_position, &QSlider::valueChanged, this, [this](int value) {
        if (!m_applying && !m_position->isSliderDown()) { seekTo(value); }
    });
    showIdle();
}

void IqPlaybackApplet::setRadioModel(RadioModel* model)
{
    m_model = model;
    if (m_model) {
        connect(m_model, &RadioModel::capabilitiesChanged, this,
                [this](bool, const RadioCapabilities&) { rebind(); });
    }
    rebind();
}

void IqPlaybackApplet::rebind()
{
    disconnect(m_statusConnection);
    m_backend = nullptr;
    if (!m_model || !m_model->isConnected() || !m_model->backendDeclaresExtension(kNamespace)) {
        showIdle();
        return;
    }
    m_backend = m_model->backend();
    if (!m_backend) {
        showIdle();
        return;
    }
    const QPointer<IRadioBackend> source = m_backend;
    m_statusConnection = connect(source, &IRadioBackend::extensionStatus, this,
        [this, source](const QString& ns, const QString& kind, const QVariantMap& status) {
            if (source && source == m_backend && ns == kNamespace && kind == QLatin1String("transport")) {
                acceptStatus(status);
            }
        });
    m_model->invokeBackendExtension(kNamespace, QStringLiteral("transport.status"));
}

void IqPlaybackApplet::acceptStatus(const QVariantMap& status)
{
    m_playing = status.value(QStringLiteral("playing")).toBool();
    const double duration = status.value(QStringLiteral("durationS")).toDouble();
    const double position = status.value(QStringLiteral("positionS")).toDouble();
    m_file->setText(status.value(QStringLiteral("file")).toString());
    m_play->setText(m_playing ? tr("Pause") : tr("Play"));
    m_gaps->setText(iqGapSummary(status.value(QStringLiteral("gapsMeasured")).toBool(),
                                 status.value(QStringLiteral("gapsExact")).toBool(),
                                 status.value(QStringLiteral("gaps")).toInt(),
                                 status.value(QStringLiteral("gapSeconds")).toDouble()));
    m_play->setEnabled(true);
    m_time->setText(QStringLiteral("%1 / %2").arg(clock(position), clock(duration)));
    m_position->setEnabled(true);
    if (!m_position->isSliderDown()) {
        m_applying = true;
        m_position->setRange(0, static_cast<int>(std::ceil(duration)));
        m_position->setValue(static_cast<int>(position));
        m_applying = false;
    }
}

void IqPlaybackApplet::showIdle()
{
    m_file->setText(tr("No IQ recording connected"));
    m_play->setText(tr("Play"));
    m_play->setEnabled(false);
    m_time->setText(QStringLiteral("--:-- / --:--"));
    m_gaps->clear();
    m_applying = true;
    m_position->setRange(0, 0);
    m_applying = false;
    m_position->setEnabled(false);
}

void IqPlaybackApplet::seekTo(int seconds)
{
    if (m_model && m_backend) {
        m_model->invokeBackendExtension(kNamespace, QStringLiteral("transport.seek"), 0, double(seconds));
    }
}

QString IqPlaybackApplet::clock(double seconds)
{
    const int s = std::max(0, static_cast<int>(seconds));
    if (s >= 3600) {
        return QStringLiteral("%1:%2:%3").arg(s / 3600).arg((s / 60) % 60, 2, 10, QLatin1Char('0'))
            .arg(s % 60, 2, 10, QLatin1Char('0'));
    }
    return QStringLiteral("%1:%2").arg(s / 60).arg(s % 60, 2, 10, QLatin1Char('0'));
}

}  // namespace AetherSDR
