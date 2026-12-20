#pragma once

#include <QString>

namespace AetherSDR::DemoRadio {

// Backend-only compatibility data for the in-process Demo radio and its
// synthetic Flex connection. Neither consumer needs the other's implementation:
// RadioConnection reads these values, not SimBackend.
inline QString serial()
{
    return QStringLiteral("DEMO-0001");
}

// Flex's line_duration field is a 1..100 rate, NOT a millisecond interval.
// Demo produces its own cadence; 100 leaves those rows ungated (#4606).
inline constexpr int kWaterfallRate = 100;

// The demo's I/Q rate. The demo receiver (SimSignalSource) runs a 192 kHz
// slice of band through a real WDSP receive chain (I/Q band demo).
inline constexpr int kIqSampleRateHz = 192000;

// The demo pan span, and the ONE definition behind its publications: the
// synthetic connect's "display pan ... bandwidth=" wire field and
// SimBackend::kDemoPanBandwidthMhz. The spectrum row is the FFT of the I/Q,
// so the span IS the I/Q rate: a different pan width would stretch the row
// and put every station at the wrong frequency.
inline constexpr double kPanBandwidthMhz = kIqSampleRateHz / 1.0e6;

} // namespace AetherSDR::DemoRadio
