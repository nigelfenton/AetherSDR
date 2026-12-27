#pragma once

#include "core/backends/iqfile/IqRecordingReader.h"
#include "core/backends/sim/IqSource.h"

#include <QString>

#include <complex>
#include <random>
#include <vector>

namespace AetherSDR {

// IqFileSource -- a recorded take as the demo radio's antenna.
//
// Plays an IqRecordingReader take (skerker's .cf32 layout, true spectrum
// orientation, which is IqSource's ANALYTIC convention, so no flip) into the
// demo's receive chain in place of IqBandScene. At the end of the take it
// starts again from the first frame.
//
// The take FOLLOWS the receiver: setCenterHz() moves the output's 0 Hz to any
// RF, and every recorded signal is mixed to where it really was on the band.
// So the pan, the flag and the audio agree wherever the operator tunes, as on
// a real radio. The take only covers its own centre +/- rate/2: whatever a
// move brings into view beyond that is empty, and a band-limiting filter
// removes it, so nothing wraps in from the far edge.
//
// Prototype for RFC #7880: a take plays at the demo's own rate, or at HALF of
// it (a 96 kHz take in the 192 kHz demo). A half-rate take is zero-stuffed to
// the demo's rate and the band-limiting filter below removes the image, so
// the take fills the middle half of the pan with noise at its own floor either
// side. Any other rate is refused at open().
class IqFileSource : public IqSource {
public:
    bool open(const QString& cf32Path, int requiredRateHz, QString* error);

    int sampleRateHz() const override { return m_outRateHz; }
    // The rate the take was recorded at (the output rate, or half of it).
    int takeRateHz() const { return int(m_reader.sampleRateHz()); }
    void setCenterHz(double hz) override { m_centerHz = hz; }
    double centerHz() const override { return m_centerHz; }
    void fill(std::complex<float>* out, std::size_t count) override;

    // The RF the take was recorded on at the current frame.
    double recordedCenterHz() const { return m_reader.centreAt(m_reader.position()); }
    int loops() const { return m_loops; }

    // Taps in the band-limiting filter (odd, linear phase).
    static constexpr int kTaps = 255;
    // Kept clear of the take's band edge, where the radio's own filter rolls
    // off: measured on Flex DAX IQ, -3 dB about 7 kHz in at 96k and 14 kHz in
    // at 192k, so the guard scales with the rate.
    static constexpr double kEdgeGuardFraction = 0.08;

private:
    void readLooping(std::complex<float>* out, std::size_t count);
    void readAtOutputRate(std::complex<float>* out, std::size_t count);
    void designFilter(double offsetHz);

    iqfile::IqRecordingReader m_reader;
    double m_centerHz = 0.0;
    int m_outRateHz = 0;              // the demo's rate
    bool m_upsample = false;          // take is at half the demo's rate
    bool m_pendingZero = false;       // a stuffed zero owed to the next fill
    std::vector<std::complex<float>> m_native;   // take-rate frames for one fill
    int m_loops = 0;

    double m_phase = 0.0;             // mixer phase, radians, continuous across fills
    double m_filterOffsetHz = 0.0;    // offset the taps were designed for
    bool m_filterValid = false;
    std::vector<std::complex<float>> m_taps;
    std::vector<std::complex<float>> m_history;   // last kTaps-1 mixed samples
    std::vector<std::complex<float>> m_work;

    // Noise at the take's own floor, for the part of the pan it does not cover.
    std::complex<float> noiseSample()
    {
        return {m_noiseSigma * m_gauss(m_rng), m_noiseSigma * m_gauss(m_rng)};
    }
    float m_noiseSigma = 0.0f;   // per component, full scale = 1
    std::mt19937 m_rng{7880u};
    std::normal_distribution<float> m_gauss{0.0f, 1.0f};
    std::vector<std::complex<float>> m_noiseDelay;   // kTaps/2 samples
    std::size_t m_noisePos = 0;
};

}  // namespace AetherSDR
