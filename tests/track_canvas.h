#pragma once
// Draws gray test pictures with exactly known positions.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <random>
#include <vector>

#include "turret/track/window.h"

struct Canvas {
    int width, height;
    std::vector<float> v;
    std::vector<uint8_t> bytes;
    std::mt19937 rng{7};

    Canvas(int w, int h, float level) : width(w), height(h), v(size_t(w) * h, level), bytes(v.size()) {}

    void Fill(float level) { std::fill(v.begin(), v.end(), level); }
    // Shaded like a ball lit from the upper left.
    void Ball(double cx, double cy, double r, double level, double shade = 0.15) {
        Draw(cx, cy, r, [&](double x, double y) { return r - std::hypot(x - cx, y - cy) + 0.5; },
             [&](double x, double y) { return level * (1 - shade * ((x - cx) + (y - cy)) / r); });
    }
    void Box(double x0, double y0, double x1, double y1, double level) {
        for (int y = std::max(0, int(y0)); y < std::min<double>(height, y1); ++y) {
            for (int x = std::max(0, int(x0)); x < std::min<double>(width, x1); ++x) v[size_t(y) * width + x] = float(level);
        }
    }
    // Patches of random brightness: something to confuse a tracker.
    void Clutter(float lo, float hi, int patch = 12, unsigned seed = 3) {
        std::mt19937 r(seed);
        std::uniform_real_distribution<float> level(lo, hi);
        for (int y = 0; y < height; y += patch) for (int x = 0; x < width; x += patch) Box(x, y, x + patch, y + patch, level(r));
    }
    turret::track::GrayImage Image(double noise = 0, double gain = 1) {
        std::normal_distribution<float> n(0, float(std::max(noise, 1e-6)));
        for (size_t i = 0; i < v.size(); ++i) {
            bytes[i] = uint8_t(std::clamp(v[i] * gain + (noise > 0 ? n(rng) : 0.0) + 0.5, 0.0, 255.0));
        }
        return {bytes.data(), width, height, size_t(width), false, 1.0f};
    }

private:
    void Draw(double cx, double cy, double r, const std::function<double(double, double)>& cover,
              const std::function<double(double, double)>& level) {
        for (int y = std::max(0, int(cy - r - 2)); y < std::min<double>(height, cy + r + 3); ++y) {
            for (int x = std::max(0, int(cx - r - 2)); x < std::min<double>(width, cx + r + 3); ++x) {
                const float a = float(std::clamp(cover(x, y), 0.0, 1.0));
                float& p = v[size_t(y) * width + x];
                p += a * (float(level(x, y)) - p);
            }
        }
    }
};
