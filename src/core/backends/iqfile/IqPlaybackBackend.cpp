#include "core/backends/iqfile/IqPlaybackBackend.h"

#include "core/backends/hl2/Hl2DbReference.h"
#include "core/backends/hl2/Hl2RxDsp.h"
#include "core/backends/iqfile/IqRecordingReader.h"

#include <QElapsedTimer>
#include <QPointer>
#include <QThread>
#include <QTimer>
#include <QtGlobal>

#include <QFileInfo>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <complex>
#include <functional>
#include <tuple>
#include <utility>
#include <vector>

namespace AetherSDR::iqfile {

namespace {

const QString kPanId = QStringLiteral("iq-0");
constexpr int kSliceId = 0;
constexpr double kMinViewHz = 1000.0;
constexpr int kFftSize = 4096;   // ~12 Hz bins at 48 kHz, ~12 frames/s: zoom shows a 170 Hz pair apart

const QStringList& modeList()
{
    static const QStringList modes{QStringLiteral("USB"), QStringLiteral("LSB"), QStringLiteral("CW"),
                                   QStringLiteral("DIGU"), QStringLiteral("DIGL"), QStringLiteral("AM"),
                                   QStringLiteral("RTTY")};
    return modes;
}

WdspChannel::Mode wdspMode(const QString& mode)
{
    if (mode == QLatin1String("LSB") || mode == QLatin1String("RTTY")) { return WdspChannel::Mode::Lsb; }
    if (mode == QLatin1String("CW")) { return WdspChannel::Mode::Cwu; }
    if (mode == QLatin1String("DIGU")) { return WdspChannel::Mode::Digu; }
    if (mode == QLatin1String("DIGL")) { return WdspChannel::Mode::Digl; }
    if (mode == QLatin1String("AM")) { return WdspChannel::Mode::Am; }
    return WdspChannel::Mode::Usb;
}

int wdspAgc(const QString& mode)
{
    const QString m = mode.trimmed().toLower();
    if (m == QLatin1String("off")) { return 0; }
    if (m == QLatin1String("slow")) { return 2; }
    if (m == QLatin1String("fast")) { return 4; }
    return 3;
}

QByteArray floatBytes(const std::vector<float>& v)
{
    return QByteArray(reinterpret_cast<const char*>(v.data()), qsizetype(v.size() * sizeof(float)));
}

}  // namespace

// Lives on the playback thread: reads the take at the real-time rate and feeds the
// receiver, looping at the end. The take is in true orientation and Hl2RxDsp takes
// the HPSDR wire's mirror image, so each sample is conjugated on the way in. Reads
// stop at each recorded retune so the new centre applies from its own frame, and at
// each gap, which plays as silence of its length. Positions are timeline frames.
class IqPlaybackPump : public QObject {
public:
    IqPlaybackPump(QString path, int64_t startFrame, std::function<void(double)> onCentre)
        : m_path(std::move(path)), m_startFrame(startFrame), m_onCentre(std::move(onCentre)) {}

    hl2::Hl2RxDsp* dsp() const { return m_dsp; }
    void setDsp(hl2::Hl2RxDsp* dsp) { m_dsp = dsp; }
    int64_t positionFrames() const { return m_position.load(std::memory_order_relaxed); }

    // Transport, on the playback thread. Pacing restarts from each resume or seek.
    void pause() { if (m_timer) { m_timer->stop(); } }
    void play()
    {
        if (!m_timer || m_timer->isActive()) { return; }
        m_clock.restart();
        m_sent = 0;
        m_timer->start();
    }
    void seek(int64_t timelineFrame)
    {
        if (!m_reader.seek(m_reader.frameAtTimeline(timelineFrame))) { return; }
        restartEvents();
        m_onCentre(m_reader.centreAt(m_reader.position()));
        m_clock.restart();
        m_sent = 0;
    }

    bool start(const hl2::Hl2RxDsp::Config& config, QString* error)
    {
        if (!m_reader.open(m_path, error) || !m_reader.seek(m_startFrame)) {
            if (error && error->isEmpty()) { *error = QStringLiteral("start beyond the end of the take"); }
            return false;
        }
        restartEvents();
        std::string why;
        if (!m_dsp->configure(config, &why)) {
            *error = QStringLiteral("receiver: %1").arg(QString::fromStdString(why));
            return false;
        }
        m_timer = new QTimer(this);
        m_timer->setTimerType(Qt::PreciseTimer);
        m_timer->setInterval(10);
        connect(m_timer, &QTimer::timeout, this, [this] { tick(); });
        m_clock.start();
        m_sent = 0;
        m_timer->start();
        return true;
    }

private:
    using Kind = IqRecordingReader::Event::Kind;

    // Index of the first Centre or Gap event at or after index i, or events().size().
    size_t playedEventFrom(size_t i) const
    {
        const auto& ev = m_reader.events();
        while (i < ev.size() && ev[i].kind != Kind::Centre && ev[i].kind != Kind::Gap) { ++i; }
        return i;
    }

    // After any jump of the reader: events at the new position are already behind it.
    void restartEvents()
    {
        const auto& ev = m_reader.events();
        size_t i = 0;
        while (i < ev.size() && ev[i].frame <= m_reader.position()) { ++i; }
        m_nextEvent = playedEventFrom(i);
        m_silence = 0;
        storePosition();
    }

    void storePosition()
    {
        m_position.store(m_reader.timelineOf(m_reader.position()) - m_silence, std::memory_order_relaxed);
    }

    void feedBlock(int64_t frames)
    {
        m_dsp->processIqBlock(m_block);
        m_sent += frames;
        storePosition();
    }

    void tick()
    {
        const double rate = m_reader.sampleRateHz();
        const auto due = static_cast<int64_t>(double(m_clock.nsecsElapsed()) * rate / 1e9);
        int64_t want = std::min<int64_t>(due - m_sent, static_cast<int64_t>(rate / 10.0));
        const auto& ev = m_reader.events();
        while (want > 0) {
            if (m_silence > 0) {
                const int64_t n = std::min(want, m_silence);
                m_block.assign(static_cast<size_t>(n), std::complex<float>{});
                m_silence -= n;
                want -= n;
                feedBlock(n);
                continue;
            }
            int64_t chunk = want;
            if (m_nextEvent < ev.size()) { chunk = std::min(chunk, ev[m_nextEvent].frame - m_reader.position()); }
            m_block.resize(static_cast<size_t>(std::max<int64_t>(chunk, 1)));
            const size_t got = chunk > 0 ? m_reader.read(m_block.data(), m_block.size()) : 0;
            if (chunk > 0 && got == 0) {          // end of the take: loop
                m_reader.seek(0);
                restartEvents();
                m_onCentre(m_reader.centreAt(0));
                continue;
            }
            if (got > 0) {
                m_block.resize(got);
                for (auto& s : m_block) { s = std::conj(s); }
                want -= static_cast<int64_t>(got);
                feedBlock(static_cast<int64_t>(got));
            }
            while (m_nextEvent < ev.size() && m_reader.position() >= ev[m_nextEvent].frame) {
                if (ev[m_nextEvent].kind == Kind::Centre) {
                    m_onCentre(ev[m_nextEvent].value);
                } else {
                    m_silence += static_cast<int64_t>(ev[m_nextEvent].value);
                    storePosition();
                }
                m_nextEvent = playedEventFrom(m_nextEvent + 1);
            }
        }
    }

    QString m_path;
    int64_t m_startFrame{0};
    std::function<void(double)> m_onCentre;
    size_t m_nextEvent{0};
    int64_t m_silence{0};   // gap frames still to play before the next read
    std::atomic<int64_t> m_position{0};
    IqRecordingReader m_reader;
    hl2::Hl2RxDsp* m_dsp{nullptr};
    QTimer* m_timer{nullptr};
    QElapsedTimer m_clock;
    int64_t m_sent{0};
    std::vector<std::complex<float>> m_block;
};

IqPlaybackBackend::IqPlaybackBackend(QObject* parent) : IRadioBackend(parent) {}

IqPlaybackBackend::~IqPlaybackBackend()
{
    stopPlayback();
}

QString IqPlaybackBackend::familyName() { return QStringLiteral("iqfile"); }
QString IqPlaybackBackend::recordingSerial() { return QStringLiteral("IQFILE-0001"); }
QString IqPlaybackBackend::recordingPath() { return qEnvironmentVariable("AETHER_IQ_FILE"); }
double IqPlaybackBackend::startSeconds() { return std::max(0.0, qEnvironmentVariable("AETHER_IQ_START_S").toDouble()); }

double IqPlaybackBackend::bfoHz(const QString& mode)
{
    if (mode == QLatin1String("RTTY")) { return -2125.0; }
    if (mode == QLatin1String("CW")) { return 600.0; }
    return 0.0;
}

std::pair<int, int> IqPlaybackBackend::defaultPassband(const QString& mode)
{
    if (mode == QLatin1String("LSB")) { return {-2900, -100}; }
    if (mode == QLatin1String("DIGU")) { return {150, 3000}; }
    if (mode == QLatin1String("DIGL")) { return {-3000, -150}; }
    if (mode == QLatin1String("CW")) { return {-250, 250}; }
    if (mode == QLatin1String("AM")) { return {-4000, 4000}; }
    if (mode == QLatin1String("RTTY")) { return {-285, 115}; }
    return {100, 2900};
}

RadioCapabilities IqPlaybackBackend::capabilities() const
{
    RadioCapabilities c;
    c.family = familyName();
    c.model = QStringLiteral("IQ recording");
    c.manufacturer = QStringLiteral("AetherSDR");
    c.canTransmit = false;
    c.txPowerMaxWatts = 0.0;
    c.hostModulates = false;
    c.hasRadioPttReadback = false;
    PanAmplitudeModel amplitude;
    amplitude.calibratedDbm = false;
    amplitude.binsAbsolute = true;
    amplitude.clientPersistsDbmRange = false;
    c.panAmplitude = amplitude;
    c.panDisplayControl = PanDisplayControl{{PanDisplayField::Geometry, PanDisplayField::FrameRate},
                                            {PanGeometryComponent::Center, PanGeometryComponent::Bandwidth}, {}};
    c.panSpanModel = PanSpanModel{false, false};
    c.receivePanBandwidthControl = ReceivePanRangeControl{SliceFrequencyControl::Authority::Engine,
        static_cast<int>(kMinViewHz), static_cast<int>(m_rateHz > 0.0 ? m_rateHz : 48000.0)};
    c.canCreateSlices = false;
    c.maxSlices = 1;
    c.maxPanadapters = 1;
    c.tuningMinHz = 0;
    c.tuningMaxHz = 60'000'000;
    c.sliceFrequencyControl = {SliceFrequencyControl::Authority::Engine, 0, 60'000'000};
    c.receiveModeControl = ReceiveModeControl{SliceFrequencyControl::Authority::Engine, modeList()};
    c.receiveFilterControl = ReceiveFilterControl{SliceFrequencyControl::Authority::Engine,
        {{QStringLiteral("USB"), 0, 11998, 2, 12000, 2, 12000},
         {QStringLiteral("DIGU"), 0, 11998, 2, 12000, 2, 12000},
         {QStringLiteral("LSB"), -12000, -2, -11998, 0, 2, 12000},
         {QStringLiteral("DIGL"), -12000, -2, -11998, 0, 2, 12000},
         {QStringLiteral("CW"), -12000, -1, 1, 12000, 2, 24000},
         {QStringLiteral("RTTY"), -12000, -1, 1, 12000, 2, 24000},
         {QStringLiteral("AM"), -12000, -100, 100, 12000, 200, 24000}}};
    c.receiveAudioControl = ReceiveAudioControl{SliceFrequencyControl::Authority::Engine};
    c.receivePanCenterControl = ReceivePanRangeControl{SliceFrequencyControl::Authority::Engine,
                                                       0, 60'000'000};
    c.sampleRatesHz = {static_cast<int>(m_rateHz > 0.0 ? m_rateHz : 48000.0)};
    c.agcModes = {QStringLiteral("off"), QStringLiteral("slow"), QStringLiteral("med"), QStringLiteral("fast")};
    c.hasAgcThreshold = true;
    c.extensions[familyName()] = QVariantMap{{QStringLiteral("transport"), true}};
    c.extensionNamespaces = {familyName()};
    return c;
}

void IqPlaybackBackend::connectRadio(const RadioConnectRequest& request)
{
    Q_UNUSED(request);
    if (m_connected) { return; }
    const QString path = recordingPath();
    IqRecordingReader probe;
    QString error;
    if (path.isEmpty()) {
        emit connectionError(tr("No IQ recording: set AETHER_IQ_FILE to a .cf32 take"));
        return;
    }
    if (!probe.open(path, &error)) {
        emit connectionError(tr("IQ recording: %1").arg(error));
        return;
    }
    m_rateHz = probe.sampleRateHz();
    m_durationS = probe.durationSeconds();
    m_file = QFileInfo(path).fileName();
    const int64_t startFrame = probe.frameAtTimeline(
        std::min<int64_t>(std::llround(startSeconds() * m_rateHz), probe.timelineFrames()));
    m_gaps = probe.gapCount();
    m_gapSeconds = double(probe.gapFrames()) / m_rateHz;
    m_gapsMeasured = probe.gapLengths() != IqRecordingReader::GapLengths::NotMeasured;
    m_gapsExact = probe.gapLengths() != IqRecordingReader::GapLengths::Minimum;
    m_centreHz = probe.centreAt(startFrame);
    probe.close();
    m_sliceHz = m_centreHz;
    m_viewCentreHz = m_centreHz;
    m_viewRequestHz = m_centreHz;
    m_viewBwHz = m_rateHz;

    hl2::Hl2RxDsp::Config config;
    config.fftSize = kFftSize;
    config.inputSampleRateHz = static_cast<int>(m_rateHz);
    config.audioSampleRateHz = 24000;
    config.mode = wdspMode(m_mode);
    config.filterLowHz = m_filterLowHz + bfoHz(m_mode);
    config.filterHighHz = m_filterHighHz + bfoHz(m_mode);
    config.agcMode = wdspAgc(m_agcMode);
    config.maximumAgcGainDb = hl2::Hl2DbReference::agcCeilingDbAtReference(m_agcThreshold);

    const quint64 session = ++m_session;
    QPointer<IqPlaybackBackend> self(this);
    m_pump = new IqPlaybackPump(path, startFrame, [self, session](double centreHz) {
        QMetaObject::invokeMethod(self, [self, session, centreHz] {
            if (self && session == self->m_session) { self->onRecordedCentre(centreHz); }
        }, Qt::QueuedConnection);
    });
    auto* dsp = new hl2::Hl2RxDsp(m_pump);
    m_pump->setDsp(dsp);
    connect(dsp, &hl2::Hl2RxDsp::spectrumReady, this, [this, session](const std::vector<float>& bins) {
        if (m_connected && session == m_session) { emit spectrumFrameReady(0, viewBins(bins)); }
    });
    connect(dsp, &hl2::Hl2RxDsp::audioReady, this, [this, session](const std::vector<float>& pcm) {
        if (!m_connected || session != m_session) { return; }
        const QByteArray bytes = floatBytes(pcm);
        publishLegacySliceAudio(kSliceId, bytes);
        publishLegacyAudio(bytes);
    });
    m_thread = new QThread;
    m_thread->setObjectName(QStringLiteral("IqPlayback"));
    m_pump->moveToThread(m_thread);
    m_thread->start();

    m_connected = true;
    m_playing = true;
    emit connected();
    emitPanGeometry();
    emit panBandwidthLimitsChanged(kPanId, kMinViewHz / 1e6, m_rateHz / 1e6);
    emitSliceState(true);

    if (!m_statusTimer) {
        m_statusTimer = new QTimer(this);
        m_statusTimer->setInterval(500);
        connect(m_statusTimer, &QTimer::timeout, this, [this] { emitTransportStatus(); });
    }
    m_statusTimer->start();

    QMetaObject::invokeMethod(m_pump, [pump = m_pump, config, self, session] {
        QString why;
        if (pump->start(config, &why)) { return; }
        QMetaObject::invokeMethod(self, [self, session, why] {
            if (!self || session != self->m_session) { return; }
            emit self->connectionError(tr("IQ recording: %1").arg(why));
            self->disconnectRadio();
        }, Qt::QueuedConnection);
    }, Qt::QueuedConnection);
}

void IqPlaybackBackend::stopPlayback()
{
    if (m_statusTimer) { m_statusTimer->stop(); }
    if (!m_thread) { return; }
    QMetaObject::invokeMethod(m_pump, [pump = m_pump] { delete pump; }, Qt::BlockingQueuedConnection);
    m_pump = nullptr;
    m_thread->quit();
    m_thread->wait();
    delete m_thread;
    m_thread = nullptr;
}

void IqPlaybackBackend::disconnectRadio()
{
    const bool was = m_connected;
    ++m_session;
    stopPlayback();
    retirePcmStreams();
    if (was) {
        m_connected = false;
        emit disconnected();
    }
}

void IqPlaybackBackend::onRecordedCentre(double centreHz)
{
    // A retune in the recording: the pan follows it and the slice keeps its frequency.
    if (!m_connected || centreHz <= 0.0 || centreHz == m_centreHz) { return; }
    m_centreHz = centreHz;
    if (m_viewBwHz >= m_rateHz) { m_viewRequestHz = m_centreHz; }
    clampView();
    m_viewRequestHz = m_viewCentreHz;
    pushReceiverSettings();
    emitPanGeometry();
}

void IqPlaybackBackend::clampView()
{
    // A geometry request sets the centre before the width, so the asked-for centre
    // is clamped again against the new width rather than lost to the old one.
    m_viewBwHz = std::clamp(m_viewBwHz, kMinViewHz, m_rateHz);
    const double lo = m_centreHz - m_rateHz / 2.0 + m_viewBwHz / 2.0;
    const double hi = m_centreHz + m_rateHz / 2.0 - m_viewBwHz / 2.0;
    m_viewCentreHz = std::clamp(m_viewRequestHz, lo, hi);
}

void IqPlaybackBackend::emitPanGeometry()
{
    emit panCenterBandwidthChanged(kPanId, m_viewCentreHz / 1e6, m_viewBwHz / 1e6);
}

QByteArray IqPlaybackBackend::viewBins(const std::vector<float>& bins) const
{
    // The bins span the recording (centre +/- rate/2, DC-centred, rising in frequency);
    // the pan gets the bins inside its view.
    const auto n = static_cast<qsizetype>(bins.size());
    if (n == 0 || m_viewBwHz >= m_rateHz) { return floatBytes(bins); }
    const double hzPerBin = m_rateHz / double(n);
    const double first = (m_viewCentreHz - m_viewBwHz / 2.0) - (m_centreHz - m_rateHz / 2.0);
    const auto k0 = std::clamp<qsizetype>(qsizetype(std::floor(first / hzPerBin)), 0, n - 1);
    const auto k1 = std::clamp<qsizetype>(qsizetype(std::ceil((first + m_viewBwHz) / hzPerBin)), k0 + 1, n);
    return QByteArray(reinterpret_cast<const char*>(bins.data() + k0), (k1 - k0) * qsizetype(sizeof(float)));
}

double IqPlaybackBackend::shiftHz() const
{
    return (m_sliceHz - m_centreHz) - bfoHz(m_mode);
}

void IqPlaybackBackend::pushReceiverSettings()
{
    if (!m_pump) { return; }
    hl2::Hl2RxDsp* dsp = m_pump->dsp();
    const WdspChannel::Mode mode = wdspMode(m_mode);
    const double bfo = bfoHz(m_mode);
    const double lo = m_filterLowHz + bfo;
    const double hi = m_filterHighHz + bfo;
    const double shift = shiftHz();
    const int agc = wdspAgc(m_agcMode);
    const double ceiling = hl2::Hl2DbReference::agcCeilingDbAtReference(m_agcThreshold);
    // Mode first: WDSP's mode change resets the passband applied before it.
    QMetaObject::invokeMethod(dsp, [dsp, mode, lo, hi, shift, agc, ceiling] {
        dsp->setMode(mode);
        dsp->setFilter(lo, hi);
        dsp->setShift(shift);
        dsp->setAgc(agc, ceiling);
    }, Qt::QueuedConnection);
}

void IqPlaybackBackend::emitSliceState(bool full)
{
    SliceDelta d;
    d.frequency = m_sliceHz / 1e6;
    d.mode = m_mode;
    d.filterLow = m_filterLowHz;
    d.filterHigh = m_filterHighHz;
    d.agcMode = m_agcMode;
    d.agcThreshold = m_agcThreshold;
    if (full) {
        d.panId = kPanId;
        d.modeList = modeList();
        d.active = true;
        d.inCapture = true;
        d.audioGain = 50.0;
        d.audioMute = false;
        d.audioPan = 50;
        d.rxAntennaList = QStringList{QStringLiteral("FILE")};
        d.rxAntenna = QStringLiteral("FILE");
    }
    emit sliceChanged(kSliceId, d);
}

void IqPlaybackBackend::setSliceFrequency(int sliceId, double hz)
{
    if (!m_connected || sliceId != kSliceId) { return; }
    m_sliceHz = hz;
    pushReceiverSettings();
    emitSliceState(false);
}

bool IqPlaybackBackend::requestReceiveTune(int sliceId, double hz, ReceiveTuneView view)
{
    if (!m_connected || sliceId != kSliceId) { return false; }
    setSliceFrequency(sliceId, hz);
    const bool outside = std::abs(hz - m_viewCentreHz) > m_viewBwHz / 2.0;
    if (view == ReceiveTuneView::Center || (view == ReceiveTuneView::Reveal && outside)) {
        m_viewRequestHz = hz;
        clampView();
        m_viewRequestHz = m_viewCentreHz;
        emitPanGeometry();
    }
    return true;
}

void IqPlaybackBackend::setSliceMode(int sliceId, const QString& mode)
{
    if (!m_connected || sliceId != kSliceId || !modeList().contains(mode)) { return; }
    m_mode = mode;
    std::tie(m_filterLowHz, m_filterHighHz) = defaultPassband(mode);
    pushReceiverSettings();
    emitSliceState(false);
}

void IqPlaybackBackend::setSliceFilter(int sliceId, int lowHz, int highHz)
{
    if (!m_connected || sliceId != kSliceId || lowHz >= highHz) { return; }
    m_filterLowHz = lowHz;
    m_filterHighHz = highHz;
    pushReceiverSettings();
    emitSliceState(false);
}

void IqPlaybackBackend::setSliceAgc(int sliceId, const QString& mode, int thresholdDb)
{
    if (!m_connected || sliceId != kSliceId) { return; }
    m_agcMode = mode;
    m_agcThreshold = thresholdDb;
    pushReceiverSettings();
    emitSliceState(false);
}

void IqPlaybackBackend::setPanCenter(const QString& panId, double hz, PanCenterIntent intent)
{
    // The view moves only inside the recording; the answer is where it landed.
    Q_UNUSED(intent);
    if (!m_connected || panId != kPanId) { return; }
    m_viewRequestHz = hz;
    clampView();
    emitPanGeometry();
}

void IqPlaybackBackend::setPanBandwidth(const QString& panId, double hz)
{
    if (!m_connected || panId != kPanId || hz <= 0.0) { return; }
    m_viewBwHz = hz;
    clampView();
    m_viewRequestHz = m_viewCentreHz;
    emitPanGeometry();
}

void IqPlaybackBackend::setKeying(bool key, const AetherSDR::TxCoordinator::Operation& operation,
                                  const AetherSDR::TxCoordinator::Completion& completion)
{
    Q_UNUSED(key);
    Q_UNUSED(operation);
    Q_UNUSED(completion);
    // Receive-only (canTransmit = false): the engine's TX guard refuses before this.
}

void IqPlaybackBackend::emitTransportStatus()
{
    if (!m_connected || !m_pump) { return; }
    const double position = m_rateHz > 0.0 ? double(m_pump->positionFrames()) / m_rateHz : 0.0;
    emit extensionStatus(familyName(), QStringLiteral("transport"),
                         QVariantMap{{QStringLiteral("file"), m_file},
                                     {QStringLiteral("positionS"), position},
                                     {QStringLiteral("durationS"), m_durationS},
                                     {QStringLiteral("gapsMeasured"), m_gapsMeasured},
                                     {QStringLiteral("gapsExact"), m_gapsExact},
                                     {QStringLiteral("gaps"), m_gaps},
                                     {QStringLiteral("gapSeconds"), m_gapSeconds},
                                     {QStringLiteral("playing"), m_playing}});
}

void IqPlaybackBackend::invokeExtension(const QString& ns, const QString& verb,
                                        quint64 requestId, const QVariant& arg)
{
    // Namespace "iqfile": transport.play / .pause / .seek <seconds> / .status;
    // each answers with the transport status (pushed as extensionStatus).
    if (ns != familyName() || !m_connected || !m_pump) {
        emit extensionError(requestId, tr("No IQ recording is playing"));
        return;
    }
    IqPlaybackPump* pump = m_pump;
    if (verb == QLatin1String("transport.pause")) {
        m_playing = false;
        QMetaObject::invokeMethod(pump, [pump] { pump->pause(); }, Qt::QueuedConnection);
    } else if (verb == QLatin1String("transport.play")) {
        m_playing = true;
        QMetaObject::invokeMethod(pump, [pump] { pump->play(); }, Qt::QueuedConnection);
    } else if (verb == QLatin1String("transport.seek")) {
        bool ok = false;
        const double seconds = arg.toDouble(&ok);
        if (!ok || seconds < 0.0) {
            emit extensionError(requestId, tr("transport.seek needs a position in seconds"));
            return;
        }
        const auto frame = static_cast<int64_t>(std::llround(seconds * m_rateHz));
        QMetaObject::invokeMethod(pump, [pump, frame] { pump->seek(frame); }, Qt::BlockingQueuedConnection);
    } else if (verb != QLatin1String("transport.status")) {
        emit extensionError(requestId, tr("Unknown IQ playback verb: %1").arg(verb));
        return;
    }
    emitTransportStatus();
    if (requestId != 0) { emit extensionResult(requestId, QVariant::fromValue(true)); }
}

}  // namespace AetherSDR::iqfile
