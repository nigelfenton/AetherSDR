#pragma once

#include "core/PcmFrame.h"

#include <QByteArray>
#include <QElapsedTimer>
#include <QList>
#include <QObject>
#include <QString>
#include <QTimer>
#include <QVector>

#include <complex>
#include <memory>
#include <vector>

#include "core/backends/hl2/Hl2Spectrum.h"
#include "core/backends/sim/IqBandScene.h"
#include "core/backends/sim/IqFileSource.h"
#include "core/backends/sim/NoiseMixer.h"

namespace AetherSDR {

namespace hl2 { class Hl2RxDsp; }  // Hl2Spectrum is included for kToneGainDb

// SimSignalSource -- the demo radio's receiver, on a worker thread (#4878).
//
// Since the I/Q band demo it is a real receive chain with a synthetic antenna:
// an IqSource (IqBandScene today) produces a 96 kHz slice of band as complex
// I/Q, and Hl2RxDsp -- the HL2's WDSP receiver, which takes any I/Q -- turns it
// into the panadapter row, the slice audio and the S-meter. What is drawn and
// what is heard are the same signal, so the filter flag, the sideband and the
// waterfall are true by construction rather than by a painter's agreement.
//
// The tuning model is the HL2's: the pan centre is the receiver's NCO, and the
// slice is a frequency shift inside the pan (shift = slice - centre).
//
// Threading contract: construct anywhere, moveToThread(worker), then touch it
// ONLY through queued calls; every public slot assumes it runs on the worker.
// Signals are emitted on the worker and cross back queued.
class SimSignalSource : public QObject {
    Q_OBJECT

public:
    explicit SimSignalSource(QObject* parent = nullptr);
    ~SimSignalSource() override;

    // The pacing quantum: one 128-sample frame at 24 kHz (5.33 ms), which is
    // 512 I/Q samples at the scene rate. Kept so SimBackend's derived
    // constants still describe the source's cadence.
    static constexpr int kSpectrumRowEveryNFrames = 9;
    static constexpr int kIqPerFrame =
        NoiseMixer::kFrameLen * IqBandScene::kSampleRateHz / NoiseMixer::kSampleRate;
    static constexpr int kFftSize = 2048 * (IqBandScene::kSampleRateHz / 96000);   // ~47 Hz bins at any rate
    static constexpr int kSpectrumFps = 25;
    static constexpr int kCwPitchHz = 600;
    static constexpr double kRttyMarkHz = 2125.0;
    // dBFS out of Hl2RxDsp -> dBm on the panadapter and S-meter, so a tone of
    // amplitude A reads 20 log10(A) + IqBandScene::kDbmAtFullScale on both
    // (iq_demo_test pins it). Hl2Spectrum scales a tone up by kToneGainDb
    // (its real-signal convention); the S-meter needs no correction.
    static constexpr double kSpectrumOffsetDb =
        IqBandScene::kDbmAtFullScale - hl2::Hl2Spectrum::kToneGainDb;
    static constexpr double kMeterOffsetDb = IqBandScene::kDbmAtFullScale;

    // Where the demodulator's zero sits relative to the dial, per mode: minus
    // the CW pitch in CW (the marker is on the signal), +2125 Hz in RTTY (the
    // dial is the mark, heard at 2125 Hz, lower sideband, #7420), else 0.
    static double carrierOffsetHz(const QString& mode);
    static bool lowerSidebandFamily(const QString& mode);

    // For tests: the scene and the receiver, valid on the worker thread.
    IqBandScene& sceneForTest() { return m_band; }
    hl2::Hl2RxDsp* dspForTest() { return m_dsp; }
    // Drive the chain without the timer (tests): generate and process
    // `frames` pacing frames synchronously.
    void runFramesForTest(int frames);

public slots:
    void startSession(quint64 session);
    void stop();

    void setKeyed(bool keyed);            // mute while keyed (Principle VI)
    void setScopeStalled(bool stalled);   // the stallscope fault

    // The DemoApplet's noise controls, queued across from the GUI thread.
    void setNoiseEnabled(const QString& channel, bool on);
    void setNoiseLevel(const QString& channel, double levelDb);
    void setNoiseKnob(const QString& channel, const QString& knob, double value);
    void loadPreset(const QString& presetName);
    void setAnf(bool on);
    void setNb(bool on);
    void setNr(bool on);
    void setFt8Enabled(bool on);

    // The slice, as the receiver sees it.
    void setVfoMhz(double mhz);
    void setMode(const QString& mode);
    void setFilter(int lowHz, int highHz);
    void setAgc(const QString& mode, int thresholdDb);
    // The panadapter centre = the receiver's NCO.
    void setPanCenterMhz(double mhz);

    // Which pans exist, as backend pan indices in creation order (#4887
    // phase 4). Every demo pan is a view of the same antenna and the same
    // receiver, so each live pan gets the same row.
    void setPanIndices(const QList<int>& indices);

signals:
    // 24 kHz stereo float32, the format AudioEngine::feedAudioData() eats.
    void audioFrameReady(const AetherSDR::PcmFrame& stereo);
    void sliceAudioFrameReady(int sliceId, const AetherSDR::PcmFrame& stereo);
    // `session` is the value startSession() was given (#6084).
    void spectrumFrameReady(int panId, quint64 session, const QByteArray& bins);
    // The slice's signal level in dBm, from the receiver's own meter.
    void sliceLevelReady(int sliceId, float dbm);

private:
    friend struct SimReceiveContractTestAccess;
    PcmProducer m_speakerPcm;
    PcmProducer m_slicePcm;
    quint64 m_session{0};
    void onTick();
    void processFrame();
    bool ensureReceiver();
    void applyTuning();
    void applyModeAndFilter();
    void landOnDial(NoiseMixer::Channel channel);
    double rfForAudioHz(double audioHz) const;
    void onDspAudio(const std::vector<float>& stereo);
    void onDspSpectrum(const std::vector<float>& binsDbfs);

    static constexpr int kSliceId = 0;

    NoiseMixer    m_audio;   // the scene's STATE: channel on/off, levels, knobs, presets
    IqBandScene   m_band;
    // AETHER_DEMO_IQ_FILE: a recorded take replaces the synthetic band (RFC #7880).
    std::unique_ptr<IqFileSource> m_file;
    IqSource*     m_source{&m_band};
    hl2::Hl2RxDsp* m_dsp{nullptr};   // child: rides moveToThread with us
    QTimer        m_timer;
    QElapsedTimer m_clock;
    qint64        m_debtNs{0};
    bool          m_keyed{false};
    bool          m_scopeStalled{false};
    QList<int>    m_panIndices{0};

    std::vector<std::complex<float>> m_iq;
    std::vector<std::complex<float>> m_wire;
    QByteArray m_rowBytes;

    double  m_vfoHz{14.100e6};
    double  m_panCenterHz{14.100e6};
    QString m_mode{QStringLiteral("USB")};
    int     m_filterLowHz{100};
    int     m_filterHighHz{2900};
    int     m_agcMode{3};
    double  m_agcMaxGainDb{45.0};
    bool    m_anf{false};
    bool    m_nr{false};
};

}  // namespace AetherSDR
