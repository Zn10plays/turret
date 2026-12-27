#pragma once
// A square cut out of a picture at any position and scale, always as 128x128
// cells. Everything the tracker measures is measured in such a window.

#include <array>
#include <cstddef>
#include <cstdint>

#include "turret/camera/camera.h"

namespace turret::track {

// Gray pixels in a camera's buffer, not copied.
struct GrayImage {
    const uint8_t* data = nullptr;
    int width = 0, height = 0;
    size_t stride = 0;          // bytes per row
    bool wide = false;          // 16 bit per pixel
    float gain = 1;             // brings the values to 0..255
};
// False for formats that can't be read directly (packed, colour).
bool ToGray(const camera::Frame& frame, GrayImage* out);

struct Window {
    static constexpr int kSize = 128;
    static constexpr int kMid = kSize / 2;          // the cell at (x, y)
    static constexpr double kMinScale = 0.25, kMaxScale = 10;

    double x = 0, y = 0;                            // picture pixels
    double scale = 1;                               // pixels per cell
    int x0 = 0, x1 = 0, y0 = 0, y1 = 0;             // cells inside the picture: [x0, x1)
    alignas(16) std::array<float, kSize * kSize> v{};

    bool empty() const { return x1 <= x0 || y1 <= y0; }
    bool inside(int cx, int cy) const { return cx >= x0 && cx < x1 && cy >= y0 && cy < y1; }
    float at(int cx, int cy) const { return v[size_t(cy) * kSize + cx]; }
    double PictureX(double cell) const { return x + (cell - kMid) * scale; }
    double PictureY(double cell) const { return y + (cell - kMid) * scale; }
};

// Each cell is the mean of the pixels it covers (between pixels if it is
// smaller than one). Cells outside the picture repeat its edge.
void Cut(const GrayImage& image, double x, double y, double scale, Window* out);

}  // namespace turret::track
