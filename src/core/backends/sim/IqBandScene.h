#pragma once

#include "core/backends/sim/IqSource.h"
#include "core/backends/sim/NoiseMixer.h"

#include <complex>
#include <cstdint>
#include <map>
#include <vector>

namespace AetherSDR {

// IqBandScene -- a synthetic slice of an HF band as complex I/Q.
//
// Every Demo Noise channel becomes something that exists in RF, at an RF
// frequency, so a real receiver can tune to it, filter it and demodulate it:
//
//   voice        an SSB phone station: the bundled speech clip modulated as
//                true single sideband (USB above 10 MHz, LSB below)
//   cw           a keyed carrier sending a Morse ID at 18 WPM, standard spacing
//   rtty         45.45 baud ITA2 FSK, 170 Hz shift, mark on the upper tone (#7420)
//   rttyrev      the same with mark on the lower tone
//   birdie       an unmodulated carrier
//   white, pink  the band's noise floor (complex Gaussian)
//   qrn          lightning clicks: impulses, broadband by nature
//   crashes      static bursts with a long decay
//   powerline    broadband buzz gated at twice the mains frequency
//   hash         switching-supply noise gated at its PRF
//   woodpecker   pulsed wideband bursts
//
// plus an FT8-style block (8-FSK, 6.25 Hz spacing, 15 s cycles) that is not
// a Demo Noise channel; setFt8Enabled() switches it.
//
// The ON/OFF state, level and knobs are READ from a NoiseMixer: the Demo
// applet, its presets and the `sim noise.*` verbs keep driving exactly the
// state they always did. Only the RF positions live here.
//
// Levels: a channel's levelDb maps to dBm as signalDbm(); a full-scale
// (amplitude 1.0) complex tone is kDbmAtFullScale. The noise channels are
// scaled so their level sets the noise power in a 2.7 kHz SSB bandwidth.
class IqBandScene : public IqSource {
public:
    static constexpr int kSampleRateHz = 96000;
    static constexpr double kDbmAtFullScale = -33.0;
    static constexpr double kSsbBandwidthHz = 2700.0;
    // A level of 0 dB is this many dBm, so the channels' default levels
    // (-14..-28) land between S9+20 and S7.
    static constexpr double kDbmAtZeroLevel = -55.0;
    // Noise channels at the same level sit this far below a carrier, measured
    // in a 2.7 kHz bandwidth.
    static constexpr double kNoiseBelowSignalDb = 15.0;
    static constexpr double kRttyShiftHz = NoiseMixer::kRttyShiftHz;
    static constexpr double kFt8ToneSpacingHz = 6.25;
    static constexpr double kFt8SymbolSeconds = 0.16;
    static constexpr int kFt8Symbols = 79;
    static constexpr double kFt8CycleSeconds = 15.0;
    static constexpr double kFt8StartSeconds = 0.5;

    explicit IqBandScene(const NoiseMixer* state);

    int sampleRateHz() const override { return kSampleRateHz; }
    void setCenterHz(double hz) override { m_centerHz = hz; }
    double centerHz() const override { return m_centerHz; }
    void fill(std::complex<float>* out, std::size_t count) override;

    // Lay the stations out around a home frequency: the voice station's
    // suppressed carrier ON it (so it is heard as soon as the demo connects),
    // the birdie 1.2 kHz up, and the CW, RTTY and FT8 stations in the parts of
    // the band where they would be on 20 m (home - 38, -15 and -26 kHz).
    void placeAround(double homeHz);
    void setStationHz(NoiseMixer::Channel channel, double hz);
    // Start a keyed station's message from the top now (a station switched on
    // begins with its call; RTTY with its second of idle mark, #7420).
    void restartKeying(NoiseMixer::Channel channel);
    double stationHz(NoiseMixer::Channel channel) const;

    void setFt8Enabled(bool on) { m_ft8On = on; }
    bool ft8Enabled() const { return m_ft8On; }
    double ft8DialHz() const { return m_ft8DialHz; }

    // Which sideband the voice station transmits: amateur convention, LSB
    // below 10 MHz.
    static bool voiceIsLowerSideband(double carrierHz) { return carrierHz < 10.0e6; }

    static double signalDbm(double levelDb) { return kDbmAtZeroLevel + levelDb; }
    static double amplitudeForDbm(double dbm);
    bool voiceAvailable();

    // Sample time since the scene started, for keying schedules.
    std::uint64_t samplesGenerated() const { return m_sample; }

private:
    struct Osc {
        double phase = 0.0;
        std::complex<float> step(double offsetHz);
    };

    bool on(NoiseMixer::Channel c) const;
    double level(NoiseMixer::Channel c) const;
    bool inBand(double offsetHz) const;
    double noiseSigmaForLevel(double levelDb) const;
    double gauss();
    double uniform();
    void loadVoice();
    double cwKey(double t) const;
    bool rttyMark(double t) const;

    const NoiseMixer* m_state;
    double m_centerHz = 14.100e6;
    std::uint64_t m_sample = 0;
    double m_epochSeconds = 0.0;
    std::map<NoiseMixer::Channel, double> m_stationHz;
    std::map<NoiseMixer::Channel, Osc> m_osc;
    std::map<NoiseMixer::Channel, double> m_keyStartSeconds;

    std::vector<std::complex<float>> m_voice;
    bool m_voiceTried = false;
    std::size_t m_voicePos = 0;

    bool m_ft8On = true;
    double m_ft8DialHz = 14.074e6;
    struct Ft8Station { double audioHz; double levelDb; int parity; std::uint32_t seed; Osc osc; double amplitude; };
    std::vector<Ft8Station> m_ft8;

    std::uint64_t m_rng = 0x1A0B5EEDULL;
    bool m_haveSpare = false;
    double m_spare = 0.0;
    double m_qrnEnv = 0.0;
    std::complex<double> m_qrnDir {1.0, 0.0};
    double m_crashEnv = 0.0;
};

}  // namespace AetherSDR
