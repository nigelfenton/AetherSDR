#pragma once

#include "core/backends/IRadioBackend.h"

#include <QString>

class QThread;
class QTimer;

namespace AetherSDR::iqfile {

class IqPlaybackPump;

// A receive-only radio whose antenna is a recorded IQ take (IqRecordingReader).
// The take is played in real time on a worker thread through hl2::Hl2RxDsp; one
// pan spans the recording (centre +/- rate/2) and one slice tunes inside it.
// It never keys and sends nothing anywhere: selecting it replaces any radio.
class IqPlaybackBackend final : public IRadioBackend {
    Q_OBJECT

public:
    explicit IqPlaybackBackend(QObject* parent = nullptr);
    ~IqPlaybackBackend() override;

    static QString familyName();      // "iqfile"
    static QString recordingSerial(); // the connect-list serial
    static QString recordingPath();   // $AETHER_IQ_FILE
    static double startSeconds();     // $AETHER_IQ_START_S (default 0)

    RadioCapabilities capabilities() const override;
    bool ownsRxAudio() const override { return true; }
    ReceiveControlPolicy receiveControlPolicy() const override { return ReceiveControlPolicy::Confirmed; }

    void connectRadio(const RadioConnectRequest& request) override;
    void disconnectRadio() override;
    bool isConnected() const override { return m_connected; }

    void setSliceFrequency(int sliceId, double hz) override;
    bool requestReceiveTune(int sliceId, double hz, ReceiveTuneView view) override;
    void setSliceMode(int sliceId, const QString& mode) override;
    void setSliceFilter(int sliceId, int lowHz, int highHz) override;
    void setSliceAgc(int sliceId, const QString& mode, int thresholdDb) override;
    void setPanCenter(const QString& panId, double hz, PanCenterIntent intent) override;
    void setPanBandwidth(const QString& panId, double hz) override;
    void setKeying(bool key, const AetherSDR::TxCoordinator::Operation& operation,
                   const AetherSDR::TxCoordinator::Completion& completion = {}) override;
    void invokeExtension(const QString& ns, const QString& verb,
                         quint64 requestId, const QVariant& arg = {}) override;

    // Audio offset of the demodulator's dial for a mode: RTTY puts the mark at
    // 2125 Hz on the lower sideband, CW the pitch on the upper (Flex conventions).
    static double bfoHz(const QString& mode);
    static std::pair<int, int> defaultPassband(const QString& mode);

private:
    void stopPlayback();
    void onRecordedCentre(double centreHz);
    void emitTransportStatus();
    void clampView();
    void emitPanGeometry();
    QByteArray viewBins(const std::vector<float>& bins) const;
    void pushReceiverSettings();
    void emitSliceState(bool full);
    double shiftHz() const;

    bool m_connected{false};
    quint64 m_session{0};
    QThread* m_thread{nullptr};
    IqPlaybackPump* m_pump{nullptr};
    QTimer* m_statusTimer{nullptr};
    QString m_file;
    double m_durationS{0.0};      // gaps included
    double m_gapSeconds{0.0};
    int m_gaps{0};
    bool m_gapsMeasured{false};
    bool m_gapsExact{true};
    bool m_playing{false};

    double m_rateHz{0.0};
    double m_centreHz{0.0};
    double m_sliceHz{0.0};
    double m_viewCentreHz{0.0};   // the pan's view: inside the recording, zoomable
    double m_viewBwHz{0.0};
    double m_viewRequestHz{0.0};  // asked-for centre; held until the next width change
    QString m_mode{QStringLiteral("USB")};
    int m_filterLowHz{100};
    int m_filterHighHz{2900};
    QString m_agcMode{QStringLiteral("med")};
    int m_agcThreshold{65};
};

}  // namespace AetherSDR::iqfile
