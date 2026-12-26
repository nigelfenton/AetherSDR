#pragma once

#include <cstdint>

namespace AetherSDR::iqfile {

// Finds the packets missing from a DAX IQ stream. A packet says two things about
// its place: a count that wraps at 16, and the radio's time of its first sample.
// The time gives a hole's exact length, the count confirms it. Arrival times are
// not used: packets come late in bunches over Wi-Fi with nothing lost.
class IqGapTracker {
public:
    struct Step {
        int64_t missingFrames = 0;  // absent from the stream before this packet
        bool exact = true;          // false: at least this many (no usable radio time)
        bool late = false;          // its place was already counted as missing
    };

    void reset() { m_havePrevious = false; }

    // count: 0-15. radioNs: time of the packet's first sample, or -1 when the
    // packet carries none.
    Step next(int count, int64_t radioNs, int64_t frames, int rateHz)
    {
        Step step;
        const bool usable = frames > 0 && rateHz > 0;
        if (m_havePrevious && usable) {
            const int skipped = (count - m_count - 1) & 15;
            const bool timed = radioNs >= 0 && m_radioNs >= 0;
            const double packetNs = double(frames) * 1e9 / rateHz;
            const double ahead = timed ? double(radioNs - m_radioNs) / packetNs : 0.0;
            const auto missing = static_cast<int64_t>(ahead + (ahead < 0.0 ? -0.5 : 0.5)) - 1;
            if (timed && skipped != 0 && missing < 0 && missing >= -kLateWindowPackets) {
                step.late = true;
                return step;        // the reference stays at the newest packet
            }
            if (timed && missing >= 0 && missing * packetNs <= kLongestHoleNs && (missing & 15) == skipped) {
                step.missingFrames = missing * frames;
            } else if (skipped != 0) {
                step.missingFrames = skipped * frames;
                step.exact = false;
            }
        }
        m_havePrevious = usable;
        m_count = count;
        m_radioNs = radioNs;
        return step;
    }

private:
    static constexpr int64_t kLateWindowPackets = 16;
    static constexpr double kLongestHoleNs = 60e9;  // longer = the radio's clock was set, not a hole

    bool m_havePrevious = false;
    int m_count = 0;
    int64_t m_radioNs = -1;
};

}  // namespace AetherSDR::iqfile
