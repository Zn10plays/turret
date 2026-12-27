#include "turret/track/blob.h"

#include <algorithm>
#include <cmath>

namespace turret::track {
namespace {

constexpr int kEdge = 5;                 // cells along the border that show the surroundings
constexpr double kMinContrast = 6;       // gray levels
constexpr double kNoiseFactor = 5;       // contrast needed over the noise of the surroundings
constexpr double kMinFill = 0.45;        // of the bounding box; a disc has 0.79

float Median(float* v, int n) {
    std::nth_element(v, v + n / 2, v + n);
    return v[n / 2];
}

}  // namespace

double Blob::diameter() const { return std::sqrt(area * 4 / 3.14159265); }

Blob BlobFinder::Find(const Window& w, double x, double y, double reach, double core) {
    Blob b;
    if (w.x1 - w.x0 < 3 * kEdge || w.y1 - w.y0 < 3 * kEdge) return b;

    // The surroundings. Inside the picture only, so along its edge a border is
    // left out rather than taken from where the target may be.
    std::array<float, 4 * N * kEdge / 2 + 64> v;
    int n = 0;
    for (int e = 0; e < kEdge; ++e) {
        for (int i = e & 1; i < N; i += 2) {
            for (const auto& [cx, cy] : {std::pair{i, e}, std::pair{i, N - 1 - e}, std::pair{e, i}, std::pair{N - 1 - e, i}}) {
                if (w.inside(cx, cy) && n < static_cast<int>(v.size())) v[n++] = w.at(cx, cy);
            }
        }
    }
    if (n < N / 2) return b;
    const float around = Median(v.data(), n);
    for (int i = 0; i < n; ++i) v[i] = std::abs(v[i] - around);
    const double noise = std::max(1.4826 * Median(v.data(), n), 0.3);
    const double needed = std::max(kMinContrast, kNoiseFactor * noise);

    // Mean difference to them over a small square.
    const auto difference = [&](int cx, int cy, int half) {
        float s = 0;
        int k = 0;
        for (int j = std::max(cy - half, w.y0); j <= std::min(cy + half, w.y1 - 1); ++j) {
            for (int i = std::max(cx - half, w.x0); i <= std::min(cx + half, w.x1 - 1); ++i) { s += w.at(i, j); ++k; }
        }
        return k ? s / k - around : 0.0f;
    };
    const int half = std::max(1, static_cast<int>(core)), r = static_cast<int>(std::ceil(reach));
    int sx = static_cast<int>(std::lround(x)), sy = static_cast<int>(std::lround(y));
    double contrast = w.inside(sx, sy) ? difference(sx, sy, half) : 0;
    if (std::abs(contrast) < needed) {
        const int mx = sx, my = sy;
        double best = 0;
        for (int j = -r; j <= r; ++j) {
            for (int i = -r; i <= r; ++i) {
                if (i * i + j * j > r * r || !w.inside(mx + i, my + j)) continue;
                const double d = difference(mx + i, my + j, 1);
                const double worth = std::abs(d) / (1 + std::hypot(i, j) / (r + 1));   // rather a near one
                if (worth > best) { best = worth; contrast = d; sx = mx + i; sy = my + j; }
            }
        }
        if (std::abs(contrast) < needed) return b;
    }

    // Fully part of the object from half the contrast, so that shading doesn't
    // shift the centre. Cells on the outline count as far as they are covered.
    const float sign = contrast > 0 ? 1.0f : -1.0f, c = static_cast<float>(std::abs(contrast));
    const float lo = std::max(0.15f * c, static_cast<float>(3 * noise)), hi = std::max(0.5f * c, lo + 1);
    const auto weight = [&](int cx, int cy) {
        return std::clamp((sign * (w.at(cx, cy) - around) - lo) / (hi - lo), 0.0f, 1.0f);
    };
    if (weight(sx, sy) <= 0) return b;
    seen_.fill(0);
    int top = 0, x0 = N, x1 = 0, y0 = N, y1 = 0;
    double area = 0, mx = 0, my = 0;
    const auto push = [&](int cx, int cy) {
        uint8_t& s = seen_[size_t(cy) * N + cx];
        if (s) return;
        s = 1;
        if (weight(cx, cy) <= 0) return;
        stack_[top++] = static_cast<int16_t>(cx);
        stack_[top++] = static_cast<int16_t>(cy);
    };
    push(sx, sy);
    while (top > 0) {
        const int cy = stack_[--top], cx = stack_[--top];
        // Reaching out of the window it is not an object but the surroundings.
        if (cx == 0 || cy == 0 || cx == N - 1 || cy == N - 1) return b;
        const float a = weight(cx, cy);
        area += a;
        mx += a * cx;
        my += a * cy;
        x0 = std::min(x0, cx); x1 = std::max(x1, cx + 1);
        y0 = std::min(y0, cy); y1 = std::max(y1, cy + 1);
        if (cx > w.x0) push(cx - 1, cy); else b.cut_off = true;
        if (cx < w.x1 - 1) push(cx + 1, cy); else b.cut_off = true;
        if (cy > w.y0) push(cx, cy - 1); else b.cut_off = true;
        if (cy < w.y1 - 1) push(cx, cy + 1); else b.cut_off = true;
    }
    if (area < 4 || area < kMinFill * (x1 - x0) * (y1 - y0)) return b;
    b.found = true;
    b.x = mx / area;
    b.y = my / area;
    b.width = x1 - x0;
    b.height = y1 - y0;
    b.area = area;
    b.contrast = contrast;
    return b;
}

}  // namespace turret::track
