#include "turret/camera/sim_scene.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <opencv2/imgproc.hpp>

namespace turret::camera {
namespace {

constexpr double kTau = 6.283185307179586;
constexpr int kBlock = 64;               // sky and ground are copied in runs of this
constexpr size_t kNoise = 1 << 14;

uint8_t Level(double v) { return static_cast<uint8_t>(std::clamp(v, 0.0, 255.0)); }

uint32_t Next(uint32_t* s) {
    *s ^= *s << 13; *s ^= *s >> 17; *s ^= *s << 5;
    return *s;
}

}  // namespace

Angles SimScene::Balloon::At(double seconds) const {
    const double phase = kTau * seconds / period;
    return {centre.yaw + swing.yaw * std::sin(phase), centre.pitch + swing.pitch * std::sin(2 * phase)};
}

double SimScene::Balloon::RadiusAt(double seconds) const {
    return radius * (1 + breathe * std::sin(kTau * seconds / period));
}

SimScene::SimScene(const CameraModel& lens) : lens_(lens), noise_(kNoise + kBlock) {
    uint32_t rng = 2463534242u;
    for (uint8_t& n : noise_) n = Next(&rng) % 8;
}

CameraModel SimScene::DefaultLens() {
    CameraModel m = CameraModel::FromLens(2048, 1088, 8.0, 5.5);
    m.distortion = {-0.08, 0.01, 0, 0, 0};
    m.mount_yaw = 0.6;
    m.mount_pitch = -0.4;
    m.mount_roll = 0.8;
    m.crosshair = {m.cx + 12, m.cy - 9};
    return m;
}

SimScene SimScene::Default(const CameraModel& lens) {
    SimScene s(lens);
    s.balloons = {
        {{0.014, 0.012}, 0.0032, 40},
        {{0.0, 0.021}, 0.0028, 225, {0.06, 0.002}, 16},       // up to 0.024 rev/s
        {{-0.024, 0.008}, 0.004, 60, {0.004, 0.002}, 25, 0.5},
    };
    // Something every 0.05 rev all around, and higher up for the pitch axis.
    for (int i = -9; i <= 9; ++i) {
        const double yaw = i * 0.05;
        s.boards.push_back({{yaw - 0.012, 0.004}, 0.016, 0.014 + 0.004 * (i & 1), i & 1 ? 95.0 : 200.0});   // houses
        s.boards.push_back({{yaw - 0.012, 0.005}, 0.004, 0.004, 40});
        s.boards.push_back({{yaw + 0.013, -0.012}, 0.012, 0.009, 230, 20});                                  // boards
        if (i % 3 == 0) {
            s.boards.push_back({{yaw + 0.02, 0.07}, 0.008, 0.008, 25});
            s.boards.push_back({{yaw - 0.01, 0.13}, 0.012, 0.009, 225, 60});
            s.boards.push_back({{yaw + 0.01, -0.07}, 0.012, 0.009, 200, 30});
        }
    }
    s.boards.push_back({{0.035, 0.02}, 0.0035, 0.05, 90, -1, true});    // the drifting balloon passes behind it
    return s;
}

void SimScene::Paint(uint8_t* out, const Roi& roi, Angles gimbal, double seconds, double light) const {
    // Where the horizon is, for each run of columns.
    std::vector<int> horizon(static_cast<size_t>(roi.width / kBlock + 1));
    for (size_t i = 0; i < horizon.size(); ++i) {
        const double x = roi.offset_x + (i + 0.5) * kBlock;
        double y = lens_.cy;
        for (int k = 0; k < 4; ++k) {
            y = std::clamp(y + lens_.WorldDirection({x, y}, gimbal).pitch * kTau * lens_.fy, -200.0, lens_.height + 200.0);
        }
        horizon[i] = static_cast<int>(std::lround(y)) - roi.offset_y;
    }
    uint8_t row[2][kNoise + kBlock];
    for (size_t i = 0; i < noise_.size(); ++i) {
        row[0][i] = Level((sky - 4 + noise_[i]) * light);
        row[1][i] = Level((ground - 4 + noise_[i]) * light);
    }
    uint32_t rng = 1 + static_cast<uint32_t>(static_cast<int64_t>(seconds * 1e6));
    for (int y = 0; y < roi.height; ++y) {
        uint8_t* p = out + size_t(y) * roi.width;
        for (int x = 0, i = 0; x < roi.width; x += kBlock, ++i) {
            std::memcpy(p + x, &row[y >= horizon[i]][Next(&rng) % kNoise], std::min(kBlock, roi.width - x));
        }
    }
    for (const Board& b : boards) if (!b.front) PaintBoard(out, roi, gimbal, b, light);
    for (const Balloon& b : balloons) PaintBalloon(out, roi, gimbal, b, seconds, light);
    for (const Board& b : boards) if (b.front) PaintBoard(out, roi, gimbal, b, light);
}

void SimScene::PaintBoard(uint8_t* out, const Roi& roi, Angles gimbal, const Board& b, double light) const {
    const auto c = lens_.Project(b.centre, gimbal);
    const double reach = kTau * lens_.fx * std::hypot(b.width, b.height) + 20;
    if (!c || c->x + reach < roi.offset_x || c->x - reach > roi.offset_x + roi.width ||
        c->y + reach < roi.offset_y || c->y - reach > roi.offset_y + roi.height) return;
    cv::Mat image(roi.height, roi.width, CV_8UC1, out);
    const int nx = b.level2 < 0 ? 1 : 6, ny = b.level2 < 0 ? 1 : 4;
    for (int iy = 0; iy < ny; ++iy) {
        for (int ix = 0; ix < nx; ++ix) {
            cv::Point corner[4];
            for (int k = 0; k < 4; ++k) {
                const int kx = ix + (k == 1 || k == 2), ky = iy + (k >= 2);
                const auto p = lens_.Project({b.centre.yaw + b.width * (double(kx) / nx - 0.5),
                                              b.centre.pitch - b.height * (double(ky) / ny - 0.5)}, gimbal);
                if (!p) return;
                corner[k] = {cvRound((p->x - roi.offset_x) * 16), cvRound((p->y - roi.offset_y) * 16)};
            }
            const double level = (ix + iy) % 2 ? b.level2 : b.level;
            cv::fillConvexPoly(image, corner, 4, Level(level * light), cv::LINE_AA, 4);
        }
    }
}

void SimScene::PaintBalloon(uint8_t* out, const Roi& roi, Angles gimbal, const Balloon& b, double seconds, double light) const {
    const Angles at = b.At(seconds);
    const auto c = lens_.Project(at, gimbal);
    const auto top = lens_.Project({at.yaw, at.pitch + b.RadiusAt(seconds)}, gimbal);
    if (!c || !top) return;
    const double r = std::hypot(top->x - c->x, top->y - c->y);
    const double cx = c->x - roi.offset_x, cy = c->y - roi.offset_y;
    const int x0 = std::max(0, int(cx - r - 1)), x1 = std::min(roi.width - 1, int(cx + r + 2));
    const int y0 = std::max(0, int(cy - r - 1)), y1 = std::min(roi.height - 1, int(cy + r + 2));
    for (int y = y0; y <= y1; ++y) {
        uint8_t* p = out + size_t(y) * roi.width;
        for (int x = x0; x <= x1; ++x) {
            const float u = float((x - cx) / r), v = float((y - cy) / r), d2 = u * u + v * v;
            const float cover = std::clamp(float(r) * (1 - std::sqrt(d2)) + 0.5f, 0.0f, 1.0f);
            if (cover <= 0) continue;
            // Lit from the upper left, with a small bright reflection.
            const float hx = u + 0.35f, hy = v + 0.4f;
            float level = float(b.level) * (1 - 0.25f * d2 - 0.12f * (u + v)) + noise_[(size_t(y) * 97 + x) % kNoise];
            if (hx * hx + hy * hy < 0.015f) level += 60;
            p[x] = Level(p[x] + cover * (level * light - p[x]));
        }
    }
}

}  // namespace turret::camera
