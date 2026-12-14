#pragma once

#include <complex>
#include <cstddef>

namespace AetherSDR {

// IqSource -- where the demo radio's receive chain gets its antenna from.
//
// The demo used to paint a picture of its audio. Since the I/Q band demo it
// generates a slice of spectrum as complex baseband and runs it through the
// same receive DSP a real SDR uses, so what is drawn and what is heard come
// from one signal. This interface is the seam that keeps the generator
// replaceable: IqBandScene synthesises a band today; a recording replayer
// (#4600 asks for I/Q replay in the demo) implements the same four calls and
// the receive chain cannot tell the difference.
//
// Convention: ANALYTIC. A positive frequency is a signal above centerHz(),
// exactly as an ideal mixer would deliver it. Any hardware-specific sign
// convention (the HPSDR wire is the conjugate) is the consumer's business.
class IqSource {
public:
    virtual ~IqSource() = default;

    // Complex samples per second. Fixed for the life of the source.
    virtual int sampleRateHz() const = 0;

    // The RF frequency that maps to 0 Hz in the output: the receiver's NCO,
    // which is also the panadapter centre. A replay source may refuse to move
    // (a recording was made at one centre); it then reports where it is.
    virtual void setCenterHz(double hz) = 0;
    virtual double centerHz() const = 0;

    // Produce the next `count` samples. Never blocks.
    virtual void fill(std::complex<float>* out, std::size_t count) = 0;
};

}  // namespace AetherSDR
