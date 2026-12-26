#pragma once
// Cuts one object out of a window by its brightness: whatever hangs together
// around a starting point and differs from the surroundings. Gives centre and
// size to a fraction of a cell for targets on a plain background, and nothing
// for all others.

#include <array>
#include <cstdint>

#include "turret/track/window.h"

namespace turret::track {

struct Blob {
    bool found = false;
    double x = 0, y = 0;                 // centre, cells
    double width = 0, height = 0, area = 0;
    double contrast = 0;                 // gray levels against the surroundings, signed
    bool cut_off = false;                // reaches the edge of the picture
    double diameter() const;             // of a disc with the same area
};

class BlobFinder {
public:
    // Starts at the most contrasting place within `reach` cells of (x, y).
    // `core`: the contrast is measured over a square of this half width.
    Blob Find(const Window& w, double x, double y, double reach, double core);

private:
    static constexpr int N = Window::kSize;
    std::array<int16_t, 2 * N * N> stack_{};
    std::array<uint8_t, N * N> seen_{};
};

}  // namespace turret::track
