#include "turret/track/window.h"

#include <algorithm>
#include <cmath>

namespace turret::track {
namespace {

constexpr int N = Window::kSize;
constexpr int kTaps = static_cast<int>(Window::kMaxScale) + 2;
constexpr int kSpan = N * static_cast<int>(Window::kMaxScale) + 2 * kTaps;

// Which pixels make up each cell along one axis, and how much they count.
struct Axis {
    int first[N], count[N];
    float weight[N][kTaps];
    int in0 = N, in1 = 0;        // cells whose centre is in the picture

    Axis(double centre, double scale, int size) {
        const double width = std::max(scale, 1.0);
        for (int i = 0; i < N; ++i) {
            const double u = centre + (i - Window::kMid) * scale;
            if (u >= -0.5 && u <= size - 0.5) { in0 = std::min(in0, i); in1 = i + 1; }
            const double lo = u - width / 2, hi = u + width / 2;
            first[i] = static_cast<int>(std::floor(lo + 0.5));
            count[i] = 0;
            for (int p = first[i]; p - 0.5 < hi && count[i] < kTaps; ++p) {
                const double overlap = std::min(hi, p + 0.5) - std::max(lo, p - 0.5);
                weight[i][count[i]++] = static_cast<float>(std::max(overlap, 0.0) / width);
            }
        }
        if (in0 > in1) in0 = in1 = 0;
    }
};

template <typename T>
void CutAs(const GrayImage& im, const Axis& ax, const Axis& ay, float* out) {
    const int lo = ax.first[0], n = std::min(ax.first[N - 1] + ax.count[N - 1] - lo, kSpan);
    // The part of the span that really exists; the rest repeats its ends.
    const int a = std::clamp(-lo, 0, n - 1), b = std::clamp(im.width - lo, 1, n);
    float sum[kSpan];
    for (int y = 0; y < N; ++y) {
        std::fill(sum, sum + n, 0.0f);
        for (int k = 0; k < ay.count[y]; ++k) {
            const float w = ay.weight[y][k] * im.gain;
            const int row = std::clamp(ay.first[y] + k, 0, im.height - 1);
            const T* p = reinterpret_cast<const T*>(im.data + size_t(row) * im.stride);
            if (a < b) {
                const T* q = p + lo;
                for (int i = a; i < b; ++i) sum[i] += w * q[i];
            }
        }
        if (a >= b) {   // all of it is left or right of the picture
            float edge = 0;
            for (int k = 0; k < ay.count[y]; ++k) {
                const int row = std::clamp(ay.first[y] + k, 0, im.height - 1);
                const T* p = reinterpret_cast<const T*>(im.data + size_t(row) * im.stride);
                edge += ay.weight[y][k] * im.gain * p[lo < 0 ? 0 : im.width - 1];
            }
            std::fill(sum, sum + n, edge);
        } else {
            std::fill(sum, sum + a, sum[a]);
            std::fill(sum + b, sum + n, sum[b - 1]);
        }
        float* o = out + size_t(y) * N;
        for (int x = 0; x < N; ++x) {
            const float* s = sum + (ax.first[x] - lo);
            float v = 0;
            for (int k = 0; k < ax.count[x]; ++k) v += ax.weight[x][k] * s[k];
            o[x] = v;
        }
    }
}

}  // namespace

bool ToGray(const camera::Frame& f, GrayImage* out) {
    if (!f.valid() || f.width <= 0 || f.height <= 0) return false;
    *out = {f.data, f.width, f.height, f.stride, false, 1.0f};
    if (f.pixel_format == "Mono8") return true;
    out->wide = true;
    if (f.pixel_format == "Mono10") out->gain = 1 / 4.0f;
    else if (f.pixel_format == "Mono12") out->gain = 1 / 16.0f;
    else if (f.pixel_format == "Mono16") out->gain = 1 / 256.0f;
    else return false;
    return f.stride >= size_t(f.width) * 2;
}

void Cut(const GrayImage& im, double x, double y, double scale, Window* out) {
    // Far outside there is nothing to see anyway; keeps the integers sane.
    x = std::clamp(x, -1e5, 1e5);
    y = std::clamp(y, -1e5, 1e5);
    scale = std::clamp(scale, Window::kMinScale, Window::kMaxScale);
    out->x = x;
    out->y = y;
    out->scale = scale;
    const Axis ax(x, scale, im.width), ay(y, scale, im.height);
    out->x0 = ax.in0; out->x1 = ax.in1;
    out->y0 = ay.in0; out->y1 = ay.in1;
    if (im.wide) CutAs<uint16_t>(im, ax, ay, out->v.data());
    else CutAs<uint8_t>(im, ax, ay, out->v.data());
}

}  // namespace turret::track
