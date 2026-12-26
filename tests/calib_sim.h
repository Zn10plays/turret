#pragma once
// A turret with a known camera, for the calibration tests: 8 mm lens on a
// 5.5 um sensor, with the usual barrel distortion and a slightly crooked mount.

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include "turret/calib/motion_solver.h"

namespace turret {

inline constexpr double kTestTau = 6.283185307179586;

inline CameraModel TrueCamera() {
    CameraModel m = CameraModel::FromLens(2048, 1088, 8, 5.5);
    m.fx = m.fy = 1467;
    m.cx += 9;
    m.cy -= 6;
    m.distortion = {-0.12, 0.05, 0.0003, -0.0002, 0};
    m.mount_yaw = -1.2;
    m.mount_pitch = 1.5;
    m.mount_roll = 1.3;
    m.crosshair = {1060, 520};
    return m;
}

struct LookOptions {
    double half_width = 290, half_height = 210;   // where the object gets to, from the middle
    int columns = 9, rows = 7;
    double pixel_noise = 0.4, pose_noise = 0.0002;
    double outliers = 0;                          // share of looks at something else
    unsigned seed = 1;
};

// The gimbal pose that puts `target` at pixel p.
inline Angles PoseFor(CameraModel m, Angles target, Pixel p) {
    m.crosshair = p;
    return m.AimAt(target);
}

inline std::vector<MotionSample> Looks(const CameraModel& truth, Angles target, const LookOptions& o = {}) {
    std::mt19937 rng(o.seed);
    std::normal_distribution<double> n(0, 1);
    std::uniform_real_distribution<double> any(0, 1);
    std::vector<MotionSample> out;
    for (int r = 0; r < o.rows; ++r)
        for (int c = 0; c < o.columns; ++c) {
            Pixel p{1023.5 + o.half_width * (2.0 * c / std::max(1, o.columns - 1) - 1),
                    543.5 + o.half_height * (2.0 * r / std::max(1, o.rows - 1) - 1)};
            const Angles g = PoseFor(truth, target, p);
            if (any(rng) < o.outliers) p = {p.x + 400 * any(rng) - 200, p.y + 400 * any(rng) - 200};
            MotionSample s;
            s.gimbal.yaw = g.yaw + o.pose_noise * n(rng);
            s.gimbal.pitch = g.pitch + o.pose_noise * n(rng);
            s.pixel = {p.x + o.pixel_noise * n(rng), p.y + o.pixel_noise * n(rng)};
            out.push_back(s);
        }
    return out;
}

// What tracking needs: something is seen at a pixel, the gimbal is sent to
// where the model says, and the object should be under the crosshair. The worst
// miss in pixels, over pixels up to the given distance from the middle.
inline double WorstMiss(const CameraModel& truth, const CameraModel& model, double half_width, double half_height) {
    double worst = 0;
    for (double pitch : {-0.1, 0.0, 0.12})
        for (int i = -2; i <= 2; ++i)
            for (int j = -2; j <= 2; ++j) {
                const Angles g{0.1, pitch};
                const Pixel p{1023.5 + half_width * i / 2, 543.5 + half_height * j / 2};
                const auto at = truth.Project(truth.WorldDirection(p, g), model.AimAt(model.WorldDirection(p, g)));
                if (!at) return 1e9;
                worst = std::max(worst, std::hypot(at->x - truth.crosshair.x, at->y - truth.crosshair.y));
            }
    return worst;
}

}  // namespace turret
