#include "turret/calib/camera_model.h"

#include <algorithm>
#include <cmath>

namespace turret {
namespace {

constexpr double kTau = 6.283185307179586;
constexpr double kRad = kTau / 360;

Vec3 TurnYaw(const Vec3& v, double a) {     // right
    const double c = std::cos(a), s = std::sin(a);
    return {c * v[0] + s * v[2], v[1], -s * v[0] + c * v[2]};
}
Vec3 TurnPitch(const Vec3& v, double a) {   // up
    const double c = std::cos(a), s = std::sin(a);
    return {v[0], c * v[1] - s * v[2], s * v[1] + c * v[2]};
}
Vec3 TurnRoll(const Vec3& v, double a) {    // clockwise
    const double c = std::cos(a), s = std::sin(a);
    return {c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]};
}

// Ideal image position -> distorted one, z = 1 plane.
Pixel Distort(Pixel n, const std::array<double, 5>& d) {
    const double r2 = n.x * n.x + n.y * n.y;
    const double k = 1 + r2 * (d[0] + r2 * (d[1] + r2 * d[4]));
    return {n.x * k + 2 * d[2] * n.x * n.y + d[3] * (r2 + 2 * n.x * n.x),
            n.y * k + d[2] * (r2 + 2 * n.y * n.y) + 2 * d[3] * n.x * n.y};
}

// Past some radius the polynomial may turn back: what is far outside the
// picture would then seem to be inside it.
bool FoldsBefore(double r2, const std::array<double, 5>& d) {
    for (int i = 1; i <= 8; ++i) {
        const double s = r2 * i / 8;
        if (1 + s * (3 * d[0] + s * (5 * d[1] + s * 7 * d[4])) <= 0) return true;
    }
    return false;
}

Vec3 ToVector(Angles a) {
    return TurnYaw(TurnPitch({0, 0, 1}, a.pitch * kTau), a.yaw * kTau);
}
Angles ToAngles(const Vec3& v) {
    return {std::atan2(v[0], v[2]) / kTau, std::atan2(-v[1], std::hypot(v[0], v[2])) / kTau};
}

}  // namespace

CameraModel CameraModel::FromLens(int width, int height, double lens_mm, double pixel_um) {
    CameraModel m;
    m.width = width;
    m.height = height;
    m.fx = m.fy = lens_mm * 1000 / pixel_um;
    m.cx = m.crosshair.x = (width - 1) / 2.0;
    m.cy = m.crosshair.y = (height - 1) / 2.0;
    m.source = "lens";
    return m;
}

Vec3 CameraModel::PixelToHead(Pixel p) const {
    const Pixel seen{(p.x - cx) / fx, (p.y - cy) / fy};
    // Fixed-point iteration, as cv::undistortPoints does.
    Pixel n = seen;
    for (int i = 0; i < 20; ++i) {
        const Pixel d = Distort(n, distortion);
        const double ex = seen.x - d.x, ey = seen.y - d.y;
        n.x += ex;
        n.y += ey;
        if (std::abs(ex) + std::abs(ey) < 1e-9) break;
    }
    const double len = std::sqrt(n.x * n.x + n.y * n.y + 1);
    const Vec3 ray{n.x / len, n.y / len, 1 / len};
    return TurnYaw(TurnPitch(TurnRoll(ray, mount_roll * kRad), mount_pitch * kRad), mount_yaw * kRad);
}

std::optional<Pixel> CameraModel::HeadToPixel(const Vec3& v) const {
    const Vec3 ray = TurnRoll(TurnPitch(TurnYaw(v, -mount_yaw * kRad), -mount_pitch * kRad), -mount_roll * kRad);
    if (ray[2] < 0.05) return std::nullopt;
    const Pixel n{ray[0] / ray[2], ray[1] / ray[2]};
    const double edge = 1.5 * std::hypot(width / fx, height / fy);
    if (std::hypot(n.x, n.y) > edge || FoldsBefore(n.x * n.x + n.y * n.y, distortion)) return std::nullopt;
    const Pixel d = Distort(n, distortion);
    return Pixel{d.x * fx + cx, d.y * fy + cy};
}

Angles CameraModel::WorldDirection(Pixel p, Angles gimbal) const {
    return ToAngles(TurnYaw(TurnPitch(PixelToHead(p), gimbal.pitch * kTau), gimbal.yaw * kTau));
}

std::optional<Pixel> CameraModel::Project(Angles world, Angles gimbal) const {
    return HeadToPixel(TurnPitch(TurnYaw(ToVector(world), -gimbal.yaw * kTau), -gimbal.pitch * kTau));
}

Angles CameraModel::AimAt(Angles world) const {
    const Vec3 c = PixelToHead(crosshair), w = ToVector(world);
    // Height only depends on pitch: c.y cos(p) - c.z sin(p) = w.y
    const double r = std::hypot(c[1], c[2]);
    const double pitch = std::atan2(c[1], c[2]) - std::asin(std::clamp(w[1] / r, -1.0, 1.0));
    const Vec3 v = TurnPitch(c, pitch);
    double yaw = std::atan2(w[0], w[2]) - std::atan2(v[0], v[2]);
    yaw = std::remainder(yaw, kTau);
    return {yaw / kTau, pitch / kTau};
}

bool LensIsUsable(const CameraModel& m) {
    for (int i = 0; i <= 8; ++i)
        for (int j = 0; j <= 8; ++j) {
            const Pixel p{(m.width - 1) * i / 8.0, (m.height - 1) * j / 8.0};
            const auto back = m.HeadToPixel(m.PixelToHead(p));
            if (!back || !(std::hypot(back->x - p.x, back->y - p.y) < 0.5)) return false;
        }
    return true;
}

CameraGeometry ToGeometry(const std::string& camera, const CameraModel& m) {
    CameraGeometry g;
    g.camera = camera;
    g.source = m.source;
    g.fx = m.fx;
    g.fy = m.fy;
    g.crosshair_x = m.crosshair.x;
    g.crosshair_y = m.crosshair.y;
    g.mount_known = m.mount_known;
    g.error_px = m.error_px;
    return g;
}

}  // namespace turret
