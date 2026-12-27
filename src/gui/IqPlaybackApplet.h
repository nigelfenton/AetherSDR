#pragma once

#include <QMetaObject>
#include <QPointer>
#include <QVariantMap>
#include <QWidget>

class QLabel;
class QPushButton;
class QSlider;

namespace AetherSDR {

class IRadioBackend;
class RadioModel;

// Transport for a recorded IQ take (#4600): play / pause, position and time.
// Bound while the connected backend declares the "iqfile" extension; it speaks
// to the player only through that extension (status pushed, verbs invoked).
class IqPlaybackApplet : public QWidget {
    Q_OBJECT

public:
    explicit IqPlaybackApplet(QWidget* parent = nullptr);
    void setRadioModel(RadioModel* model);

private:
    void rebind();
    void acceptStatus(const QVariantMap& status);
    void showIdle();
    void seekTo(int seconds);
    static QString clock(double seconds);

    RadioModel* m_model{nullptr};
    QPointer<IRadioBackend> m_backend;
    QMetaObject::Connection m_statusConnection;
    QLabel* m_file{nullptr};
    QPushButton* m_play{nullptr};
    QSlider* m_position{nullptr};
    QLabel* m_time{nullptr};
    QLabel* m_gaps{nullptr};
    bool m_playing{false};
    bool m_applying{false};
};

}  // namespace AetherSDR
