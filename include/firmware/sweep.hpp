#pragma once

#include "firmware/types.hpp"

#include <algorithm>
#include <limits>

namespace analyzer {

// Each hop samples one side of the IF passband, away from tuner roll-off and DC.
struct SweepTrace {
    Spectrum frame{};
    uint32_t frequency[kQuasiPeakBins]{};
    uint32_t start = 0, spacing = 0, points = 0, next = 0;
    uint32_t center = 0, tilePoints = 0, pointsPerTile = 0;

    void begin(const SweepSettings& bounds, uint32_t rate, int sourceBins) {
        start = bounds.start;
        spacing = rate / sourceBins;
        points = (bounds.stop - start) / spacing + 1;
        pointsPerTile = (rate / 4) / spacing;
        next = 0;
        frame.bins = std::min<uint32_t>(points, kQuasiPeakBins);
        frame.peak = 0;
        frame.clipped = 0;
        std::fill_n(frame.db, frame.bins, -std::numeric_limits<float>::infinity());
        planTile();
    }

    void planTile() {
        tilePoints = std::min(pointsPerTile, points - next);
        const uint32_t first = start + next * spacing;
        const uint32_t halfTile = pointsPerTile * spacing / 2;
        center = first + 3 * halfTile;
        if (center > kMaxFrequency) center = first - halfTile;
    }

    bool append(const Spectrum& tile) {
        frame.clipped |= tile.clipped;
        for (uint32_t i = next; i < next + tilePoints; ++i) {
            const uint32_t hz = start + i * spacing;
            const int64_t scaled = (static_cast<int64_t>(hz) - tile.center) * tile.bins;
            const int source = tile.bins / 2 + (scaled + (scaled < 0 ? -1 : 1) *
                static_cast<int64_t>(tile.rate / 2)) / tile.rate;
            const unsigned column = static_cast<uint64_t>(i) * frame.bins / points;
            if (tile.db[source] > frame.db[column]) {
                frame.db[column] = tile.db[source];
                frequency[column] = hz;
                if (frame.db[column] > frame.db[frame.peak]) frame.peak = column;
            }
        }
        next += tilePoints;
        if (next == points) {
            ++frame.sequence;
            return true;
        }
        planTile();
        return false;
    }
};

}
