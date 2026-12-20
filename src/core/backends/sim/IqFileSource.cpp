#include "core/backends/sim/IqFileSource.h"

#include <algorithm>

namespace AetherSDR {

bool IqFileSource::open(const QString& cf32Path, int requiredRateHz, QString* error)
{
    if (!m_reader.open(cf32Path, error))
        return false;
    if (int(m_reader.sampleRateHz()) != requiredRateHz) {
        if (error) {
            *error = QStringLiteral("take is %1 Hz; the demo plays only %2 Hz")
                         .arg(m_reader.sampleRateHz()).arg(requiredRateHz);
        }
        m_reader.close();
        return false;
    }
    if (m_reader.frameCount() <= 0) {
        if (error)
            *error = QStringLiteral("take has no frames");
        m_reader.close();
        return false;
    }
    return true;
}

void IqFileSource::fill(std::complex<float>* out, std::size_t count)
{
    std::size_t done = 0;
    bool rewound = false;
    while (done < count) {
        const std::size_t got = m_reader.read(out + done, count - done);
        done += got;
        if (done < count) {
            // A read that returns nothing straight after a rewind is a broken
            // file, not an end: pad with silence rather than spin.
            if ((got == 0 && rewound) || !m_reader.seek(0)) {
                std::fill(out + done, out + count, std::complex<float>{});
                return;
            }
            ++m_loops;
            rewound = true;
        } else {
            rewound = false;
        }
    }
}

}  // namespace AetherSDR
