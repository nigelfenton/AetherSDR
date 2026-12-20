#pragma once

#include "core/backends/iqfile/IqRecordingReader.h"
#include "core/backends/sim/IqSource.h"

#include <QString>

namespace AetherSDR {

// IqFileSource -- a recorded take as the demo radio's antenna.
//
// Plays an IqRecordingReader take (skerker's .cf32 layout, true spectrum
// orientation, which is IqSource's ANALYTIC convention, so no flip) into the
// demo's receive chain in place of IqBandScene. A recording was made at one
// centre, so setCenterHz() does not move it: centerHz() reports the take's
// centre at the current frame, and the receiver measures its shift from that.
// At the end of the take it starts again from the first frame.
//
// Prototype for RFC #7880: only takes at the demo's own rate play; anything
// else is refused at open().
class IqFileSource : public IqSource {
public:
    bool open(const QString& cf32Path, int requiredRateHz, QString* error);

    int sampleRateHz() const override { return int(m_reader.sampleRateHz()); }
    void setCenterHz(double) override {}
    double centerHz() const override { return m_reader.centreAt(m_reader.position()); }
    void fill(std::complex<float>* out, std::size_t count) override;

    int loops() const { return m_loops; }

private:
    iqfile::IqRecordingReader m_reader;
    int m_loops = 0;
};

}  // namespace AetherSDR
