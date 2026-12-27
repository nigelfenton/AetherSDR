#pragma once

#include <QObject>
#include <QString>

#include <algorithm>
#include <cmath>

namespace AetherSDR {

// One line on whether an IQ take is whole, shared by the recorder and playback tiles.
inline QString iqGapSummary(bool measured, bool exact, int gaps, double missingSeconds)
{
    if (gaps <= 0) { return measured ? QObject::tr("No gaps") : QObject::tr("Gaps not measured"); }
    const QString length = missingSeconds < 1.0
        ? QObject::tr("%1 ms").arg(std::max(1L, std::lround(missingSeconds * 1000.0)))
        : QObject::tr("%1 s").arg(missingSeconds, 0, 'f', 2);
    const QString count = gaps == 1 ? QObject::tr("1 gap") : QObject::tr("%1 gaps").arg(gaps);
    return exact ? QObject::tr("%1, %2 missing").arg(count, length)
                 : QObject::tr("%1, at least %2 missing").arg(count, length);
}

}  // namespace AetherSDR
