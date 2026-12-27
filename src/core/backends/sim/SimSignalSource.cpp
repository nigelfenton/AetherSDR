#include "core/backends/sim/SimSignalSource.h"

#include "core/backends/hl2/Hl2RxDsp.h"

#include <QDebug>

#include <algorithm>
#include <cmath>

namespace AetherSDR {

namespace {

WdspChannel::Mode wdspModeFor(const QString& mode)
{
    const QString u = mode.toUpper();
    if (u == QLatin1String("LSB"))  return WdspChannel::Mode::Lsb;
    if (u == QLatin1String("DSB"))  return WdspChannel::Mode::Dsb;
    if (u == QLatin1String("CWL"))  return WdspChannel::Mode::Cwl;
    if (u == QLatin1String("CW") || u == QLatin1String("CWU")) return WdspChannel::Mode::Cwu;
    if (u == QLatin1String("FM") || u == QLatin1String("NFM")) return WdspChannel::Mode::Fm;
    if (u == QLatin1String("AM"))   return WdspChannel::Mode::Am;
    if (u == QLatin1String("SAM"))  return WdspChannel::Mode::Sam;
    if (u == QLatin1String("DIGU")) return WdspChannel::Mode::Digu;
    if (u == QLatin1String("DIGL") || u == QLatin1String("RTTY")) return WdspChannel::Mode::Digl;
    return WdspChannel::Mode::Usb;
}

int wdspAgcFor(const QString& mode)
{
    const QString m = mode.toLower();
    if (m == QLatin1String("off"))  return 0;
    if (m == QLatin1String("slow")) return 2;
    if (m == QLatin1String("fast")) return 4;
    return 3;
}

}  // namespace

SimSignalSource::SimSignalSource(QObject* parent) : QObject(parent), m_band(&m_audio)
{
    // A member QObject has NO parent by default, and moveToThread() moves
    // children only, so the timer is parented to ride along (see #4878).
    m_timer.setParent(this);
    m_timer.setTimerType(Qt::CoarseTimer);
    m_timer.setInterval(10);
    connect(&m_timer, &QTimer::timeout, this, &SimSignalSource::onTick);

    // The out-of-the-box band: a noise floor, a phone station on the dial
    // (talking in overs, with two weak ones further up), a CW station and an
    // RTTY station further down, and an FT8 block. Levels follow a 20 m band
    // captured on an HL2 (14 Dec 2026). Every one is a real RF signal: click on it
    // in the pan to hear it.
    m_audio.setEnabled(NoiseMixer::Channel::Pink, true);
    m_audio.setLevelDb(NoiseMixer::Channel::Pink, -28.0);
    m_audio.setEnabled(NoiseMixer::Channel::Voice, true);
    m_audio.setLevelDb(NoiseMixer::Channel::Voice, -6.0);
    m_audio.setEnabled(NoiseMixer::Channel::Cw, true);
    m_audio.setLevelDb(NoiseMixer::Channel::Cw, -30.0);
    m_audio.setEnabled(NoiseMixer::Channel::Rtty, true);
    m_audio.setLevelDb(NoiseMixer::Channel::Rtty, -32.0);
    m_audio.setKnob(NoiseMixer::Channel::Birdie, QStringLiteral("hz"), 1200.0);
    m_band.setCenterHz(m_panCenterHz);
    m_band.placeAround(m_vfoHz);

    // A recorded take as the antenna (RFC #7880 prototype). It must be at the
    // demo's own rate; anything else is refused and the synthetic band stays.
    const QString takePath = qEnvironmentVariable("AETHER_DEMO_IQ_FILE");
    if (!takePath.isEmpty()) {
        auto file = std::make_unique<IqFileSource>();
        QString error;
        if (file->open(takePath, IqBandScene::kSampleRateHz, &error, IqBandScene::kDbmAtFullScale)) {
            qInfo().noquote() << "demo antenna: recorded take" << takePath
                                     << "centre" << file->centerHz() << "Hz"
                                     << (file->levelCalibrated()
                                             ? QStringLiteral("level calibrated, %1 dB").arg(file->levelGainDb(), 0, 'f', 1)
                                             : QStringLiteral("no level reference"));
            m_file = std::move(file);
            m_source = m_file.get();
        } else {
            qWarning().noquote() << "demo antenna: cannot play" << takePath << "-" << error;
        }
    }

    // The receiver is a child, so it follows us to the worker. Its WDSP
    // channel is built on first startSession(), on the worker.
    m_dsp = new hl2::Hl2RxDsp(this);
    connect(m_dsp, &hl2::Hl2RxDsp::audioReady, this, &SimSignalSource::onDspAudio,
            Qt::DirectConnection);
    connect(m_dsp, &hl2::Hl2RxDsp::spectrumReady, this, &SimSignalSource::onDspSpectrum,
            Qt::DirectConnection);
    connect(m_dsp, &hl2::Hl2RxDsp::meterUpdate, this, [this](float dbfs) {
        emit sliceLevelReady(kSliceId, static_cast<float>(dbfs + kMeterOffsetDb));
    }, Qt::DirectConnection);

    m_iq.resize(kIqPerFrame);
    m_wire.resize(kIqPerFrame);
}

SimSignalSource::~SimSignalSource() = default;

bool SimSignalSource::ensureReceiver()
{
    if (m_dsp->isConfigured())
        return true;
    hl2::Hl2RxDsp::Config cfg;
    cfg.inputSampleRateHz = IqBandScene::kSampleRateHz;
    cfg.audioSampleRateHz = NoiseMixer::kSampleRate;
    // One pacing frame per WDSP block, so each tick yields one 128-sample
    // 24 kHz audio frame, the cadence the demo always had.
    cfg.dspBlockSize = kIqPerFrame;
    cfg.fftSize = kFftSize;
    cfg.mode = wdspModeFor(m_mode);
    const double offset = carrierOffsetHz(m_mode);
    cfg.filterLowHz = m_filterLowHz - offset;
    cfg.filterHighHz = m_filterHighHz - offset;
    cfg.agcMode = m_agcMode;
    cfg.maximumAgcGainDb = m_agcMaxGainDb;
    // Synchronous: the demo paces its own I/Q, so the receiver can answer each
    // block in place instead of running WDSP's output thread ahead of it.
    cfg.blockForOutput = true;
    std::string error;
    if (!m_dsp->configure(cfg, &error)) {
        qWarning() << "SimSignalSource: receiver did not build:" << QString::fromStdString(error);
        return false;
    }
    m_dsp->setSpectrumRateFps(kSpectrumFps);
    m_dsp->setAudioMuted(m_keyed);
    m_dsp->setAutoNotch(m_anf, hl2::Hl2RxDsp::kDefaultAnfLevel);
    m_dsp->setNoiseReduction(m_nr, hl2::Hl2RxDsp::kDefaultNrLevel);
    m_dsp->setNoiseBlanker(m_audio.noiseBlank() ? WdspChannel::NoiseBlanker::Impulse
                                                : WdspChannel::NoiseBlanker::Off,
                           50, WdspChannel::NoiseBlankerFill::Zero);
    applyModeAndFilter();
    applyTuning();
    return true;
}

void SimSignalSource::startSession(quint64 session)
{
    const bool speakerOk = m_speakerPcm.start(PcmPurpose::Speaker, -1, {}, session);
    const bool sliceOk = m_slicePcm.start(PcmPurpose::Slice, kSliceId, {}, session);
    if (!speakerOk || !sliceOk) {
        qWarning() << "SimSignalSource: producer refused session" << session
                   << "(speaker =" << speakerOk << ", slice =" << sliceOk << ")";
    }
    m_session = session;
    ensureReceiver();
    m_clock.invalidate();
    m_debtNs = 0;
    m_timer.start();
}

void SimSignalSource::stop()
{
    m_speakerPcm.invalidate();
    m_slicePcm.invalidate();
    m_timer.stop();
    m_clock.invalidate();
    m_debtNs = 0;
}

void SimSignalSource::setKeyed(bool keyed)
{
    m_keyed = keyed;
    m_dsp->setAudioMuted(keyed);
}

void SimSignalSource::setScopeStalled(bool stalled)
{
    m_scopeStalled = stalled;
}

void SimSignalSource::onTick()
{
    if (!m_clock.isValid()) {
        m_clock.start();
        m_debtNs = 0;
        return;
    }
    m_debtNs += m_clock.nsecsElapsed();
    m_clock.restart();

    constexpr qint64 kNsPerFrame =
        (static_cast<qint64>(NoiseMixer::kFrameLen) * 1'000'000'000)
        / NoiseMixer::kSampleRate;
    constexpr int kMaxFramesPerTick = 8;
    int frames = static_cast<int>(m_debtNs / kNsPerFrame);
    if (frames > kMaxFramesPerTick) {
        frames = kMaxFramesPerTick;
        m_debtNs = 0;
    } else {
        m_debtNs -= static_cast<qint64>(frames) * kNsPerFrame;
    }
    for (int i = 0; i < frames; ++i)
        processFrame();
}

void SimSignalSource::runFramesForTest(int frames)
{
    ensureReceiver();
    for (int i = 0; i < frames; ++i)
        processFrame();
}

void SimSignalSource::processFrame()
{
    if (!m_dsp->isConfigured())
        return;
    m_source->fill(m_iq.data(), m_iq.size());
    // Hl2RxDsp speaks the HPSDR wire convention, the CONJUGATE of analytic
    // I/Q: it conjugates back for its spectrum and hands the wire to WDSP as
    // is. Give it the wire, or every sideband mirrors (iq_demo_test).
    for (std::size_t n = 0; n < m_iq.size(); ++n)
        m_wire[n] = std::conj(m_iq[n]);
    m_dsp->processIqBlock(m_wire);
}

void SimSignalSource::onDspAudio(const std::vector<float>& stereo)
{
    QByteArray bytes(reinterpret_cast<const char*>(stereo.data()),
                     static_cast<qsizetype>(stereo.size() * sizeof(float)));
    // Keyed: exact silence (Principle VI), not the receiver's decaying tail.
    if (m_keyed)
        bytes.fill('\0');
    if (const auto frame = m_speakerPcm.legacyStereo24(bytes))
        emit audioFrameReady(*frame);
    if (const auto frame = m_slicePcm.legacyStereo24(bytes))
        emit sliceAudioFrameReady(kSliceId, *frame);
}

void SimSignalSource::onDspSpectrum(const std::vector<float>& binsDbfs)
{
    if (m_scopeStalled)
        return;
    m_rowBytes.resize(static_cast<qsizetype>(binsDbfs.size() * sizeof(float)));
    auto* out = reinterpret_cast<float*>(m_rowBytes.data());
    for (std::size_t i = 0; i < binsDbfs.size(); ++i)
        out[i] = static_cast<float>(binsDbfs[i] + kSpectrumOffsetDb);
    for (const int pan : m_panIndices)
        emit spectrumFrameReady(pan, m_session, m_rowBytes);
}

void SimSignalSource::setPanIndices(const QList<int>& indices)
{
    m_panIndices = indices;
}

double SimSignalSource::carrierOffsetHz(const QString& mode)
{
    const QString u = mode.toUpper();
    if (u == QLatin1String("CW") || u == QLatin1String("CWU")) return -kCwPitchHz;
    if (u == QLatin1String("CWL")) return kCwPitchHz;
    if (u == QLatin1String("RTTY")) return kRttyMarkHz;
    return 0.0;
}

bool SimSignalSource::lowerSidebandFamily(const QString& mode)
{
    const QString u = mode.toUpper();
    return u == QLatin1String("LSB") || u == QLatin1String("DIGL")
        || u == QLatin1String("CWL") || u == QLatin1String("RTTY");
}

double SimSignalSource::rfForAudioHz(double audioHz) const
{
    // Inverse of the demodulator: USB family hears rf - zero, LSB family
    // zero - rf, where zero = dial + carrierOffsetHz(mode).
    const double zero = m_vfoHz + carrierOffsetHz(m_mode);
    return lowerSidebandFamily(m_mode) ? zero - audioHz : zero + audioHz;
}

void SimSignalSource::landOnDial(NoiseMixer::Channel channel)
{
    using C = NoiseMixer::Channel;
    switch (channel) {
    case C::Rtty:
    case C::RttyReversed:
        // #7420: an RTTY station switched on lands with its upper tone on
        // the dial (the M line in RTTY mode), then stays put in RF.
        m_band.setStationHz(channel, m_vfoHz);
        m_band.restartKeying(channel);
        break;
    case C::Voice:
        // A phone station switched on starts talking: a fresh over.
        m_band.setStationHz(channel, m_vfoHz);
        m_band.restartKeying(channel);
        break;
    case C::Cw:
        m_band.setStationHz(channel, rfForAudioHz(m_audio.channel(C::Cw).hz > 0
                                                      ? m_audio.channel(C::Cw).hz : 700.0));
        m_band.restartKeying(channel);
        break;
    case C::Birdie:
        m_band.setStationHz(channel, rfForAudioHz(m_audio.channel(C::Birdie).hz));
        break;
    default:
        break;
    }
}

void SimSignalSource::setNoiseEnabled(const QString& channel, bool on)
{
    bool ok = false;
    const NoiseMixer::Channel c = NoiseMixer::fromName(channel, &ok);
    if (!ok) return;
    if (on && !m_audio.channel(c).enabled)
        landOnDial(c);
    m_audio.setEnabled(c, on);
}

void SimSignalSource::setNoiseLevel(const QString& channel, double levelDb)
{
    bool ok = false;
    const NoiseMixer::Channel c = NoiseMixer::fromName(channel, &ok);
    if (ok) m_audio.setLevelDb(c, levelDb);
}

void SimSignalSource::setNoiseKnob(const QString& channel, const QString& knob,
                                   double value)
{
    bool ok = false;
    const NoiseMixer::Channel c = NoiseMixer::fromName(channel, &ok);
    if (!ok) return;
    const bool pitchChanged = knob == QLatin1String("hz") && m_audio.channel(c).hz != value;
    m_audio.setKnob(c, knob, value);
    // The birdie's and CW's "hz" knob is the PITCH the operator wants to hear
    // it at: re-anchor the carrier in RF so the current demodulation sounds it
    // there, then it stays put like any station.
    // The applet re-sends every knob on connect; an unchanged value is not a
    // request to move the station.
    if ((c == NoiseMixer::Channel::Birdie || c == NoiseMixer::Channel::Cw) && pitchChanged)
        m_band.setStationHz(c, rfForAudioHz(value));
}

void SimSignalSource::loadPreset(const QString& presetName)
{
    QList<NoiseMixer::Channel> wasOn;
    for (NoiseMixer::Channel c : NoiseMixer::allChannels())
        if (m_audio.channel(c).enabled) wasOn << c;
    m_audio.loadPreset(presetName);
    for (NoiseMixer::Channel c : NoiseMixer::allChannels())
        if (m_audio.channel(c).enabled && !wasOn.contains(c)) landOnDial(c);
}

void SimSignalSource::setAnf(bool on)
{
    m_anf = on;
    m_dsp->setAutoNotch(on, hl2::Hl2RxDsp::kDefaultAnfLevel);
}

void SimSignalSource::setNb(bool on)
{
    m_audio.setNoiseBlank(on);
    m_dsp->setNoiseBlanker(on ? WdspChannel::NoiseBlanker::Impulse : WdspChannel::NoiseBlanker::Off,
                           50, WdspChannel::NoiseBlankerFill::Zero);
}

void SimSignalSource::setNr(bool on)
{
    m_nr = on;
    m_dsp->setNoiseReduction(on, hl2::Hl2RxDsp::kDefaultNrLevel);
}

void SimSignalSource::setFt8Enabled(bool on)
{
    m_band.setFt8Enabled(on);
}

void SimSignalSource::setVfoMhz(double mhz)
{
    m_vfoHz = mhz * 1.0e6;
    applyTuning();
}

void SimSignalSource::setMode(const QString& mode)
{
    m_mode = mode.toUpper();
    applyModeAndFilter();
    applyTuning();
}

void SimSignalSource::setFilter(int lowHz, int highHz)
{
    m_filterLowHz = lowHz;
    m_filterHighHz = highHz;
    applyModeAndFilter();
}

void SimSignalSource::setAgc(const QString& mode, int thresholdDb)
{
    m_agcMode = wdspAgcFor(mode);
    // AGC-T is the gain ceiling: a higher threshold lets weaker signals (and
    // the noise) come up further. 65, the slice default, gives 45 dB.
    m_agcMaxGainDb = std::clamp(static_cast<double>(thresholdDb) - 20.0, 0.0, 100.0);
    if (m_dsp->isConfigured())
        m_dsp->setAgc(m_agcMode, m_agcMaxGainDb);
}

void SimSignalSource::setPanCenterMhz(double mhz)
{
    m_panCenterHz = mhz * 1.0e6;
    applyTuning();
}

void SimSignalSource::applyTuning()
{
    m_band.setCenterHz(m_panCenterHz);
    // A recorded take follows the pan too: it mixes each recorded signal to
    // its true RF about the new centre, so pan, flag and audio agree.
    if (m_source != &m_band)
        m_source->setCenterHz(m_panCenterHz);
    if (!m_dsp->isConfigured())
        return;
    // The slice is a shift inside the pan: the antenna's 0 Hz is the pan centre.
    m_dsp->setShift(m_vfoHz - m_source->centerHz() + carrierOffsetHz(m_mode));
}

void SimSignalSource::applyModeAndFilter()
{
    if (!m_dsp->isConfigured())
        return;
    // Mode first: SetRXAMode rebuilds the passband from WDSP's own idea of
    // the mode, so the filter is re-applied after it.
    m_dsp->setMode(wdspModeFor(m_mode));
    const double offset = carrierOffsetHz(m_mode);
    m_dsp->setFilter(m_filterLowHz - offset, m_filterHighHz - offset);
}

}  // namespace AetherSDR
