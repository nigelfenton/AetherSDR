#pragma once

#include <QMetaObject>
#include <QThread>
#include <QVariantMap>
#include <QWidget>

class QLabel;
class QPushButton;

namespace AetherSDR {

class RadioModel;
namespace iqfile { class IqRecorder; }

// Record / Stop for the DAX IQ stream of a pan (#4600). The recorder only
// listens: a stream must already be flowing (TCI IQ or the DAX IQ applet).
class IqRecorderApplet : public QWidget {
    Q_OBJECT

public:
    explicit IqRecorderApplet(QWidget* parent = nullptr);
    ~IqRecorderApplet() override;
    void setRadioModel(RadioModel* model);
    iqfile::IqRecorder* recorder() const { return m_recorder; }

    // AETHER_IQ_RECORD_DIR, else <app local data>/iq-recordings.
    static QString recordFolder();

private:
    void toggle();
    void startRecording();
    void stopRecording();
    void acceptStatus(const QVariantMap& status);
    void dropBindings();
    static QString clock(double seconds);

    RadioModel* m_model{nullptr};
    QThread m_thread;
    iqfile::IqRecorder* m_recorder{nullptr};
    QMetaObject::Connection m_centreConnection;
    QMetaObject::Connection m_txConnection;
    QMetaObject::Connection m_streamConnection;
    QMetaObject::Connection m_levelConnection;
    QLabel* m_file{nullptr};
    QPushButton* m_record{nullptr};
    QLabel* m_time{nullptr};
    QLabel* m_info{nullptr};
    QString m_state{QStringLiteral("idle")};
};

}  // namespace AetherSDR
