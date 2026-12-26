#include "turret/calib/camera_model.h"
#include "turret/core/pose_history.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>

using namespace turret;
using Catch::Approx;

namespace {
CameraModel Tilted() {
    CameraModel m = CameraModel::FromLens(2048, 1088, 12, 5.5);
    m.distortion = {-0.2, 0.08, 0.001, -0.0005, 0.01};
    m.mount_yaw = 1.5;
    m.mount_pitch = -2;
    m.mount_roll = 3;
    m.crosshair = {1100, 500};
    return m;
}
}  // namespace

TEST_CASE("the signs: right of the centre is right, above it is up") {
    const CameraModel m = CameraModel::FromLens(2048, 1088, 12, 5.5);
    const Angles centre = m.WorldDirection({m.cx, m.cy}, {0.1, 0.05});
    CHECK(centre.yaw == Approx(0.1));
    CHECK(centre.pitch == Approx(0.05));
    CHECK(m.WorldDirection({m.cx + 100, m.cy}, {}).yaw > 0);
    CHECK(m.WorldDirection({m.cx, m.cy - 100}, {}).pitch > 0);
    // 12 mm / 5.5 um = 2182 px; one focal length to the side is 45 degrees.
    CHECK(m.WorldDirection({m.cx + m.fx, m.cy}, {}).yaw == Approx(0.125));
}

TEST_CASE("clockwise roll: what is above in the picture is really up and to the right") {
    CameraModel m = CameraModel::FromLens(2048, 1088, 12, 5.5);
    m.mount_roll = 10;
    const Angles a = m.WorldDirection({m.cx, m.cy - 200}, {});
    CHECK(a.yaw > 0);
    CHECK(a.pitch > 0);
}

TEST_CASE("pixel to world and back, with distortion and tilt") {
    const CameraModel m = Tilted();
    for (double x : {0.0, 400.0, 1100.0, 2047.0})
        for (double y : {0.0, 544.0, 1087.0}) {
            const Angles gimbal{0.2, -0.1};
            const auto p = m.Project(m.WorldDirection({x, y}, gimbal), gimbal);
            REQUIRE(p);
            CHECK(std::abs(p->x - x) < 0.01);
            CHECK(std::abs(p->y - y) < 0.01);
        }
    CHECK_FALSE(m.Project({0.5, 0}, {}));
}

TEST_CASE("AimAt puts the crosshair on the target") {
    const CameraModel m = Tilted();
    for (const Angles world : {Angles{0, 0}, Angles{0.2, 0.1}, Angles{-0.3, -0.15}}) {
        const auto p = m.Project(world, m.AimAt(world));
        REQUIRE(p);
        CHECK(std::abs(p->x - m.crosshair.x) < 0.01);
        CHECK(std::abs(p->y - m.crosshair.y) < 0.01);
    }
}

TEST_CASE("what is far outside the picture doesn't appear in it") {
    CameraModel m = CameraModel::FromLens(2048, 1088, 5.5, 5.5);
    m.distortion = {-0.2, 0, 0, 0, 0};   // turns back at 52 degrees
    CHECK(m.Project({0.12, 0}, {}));
    CHECK_FALSE(m.Project({0.18, 0}, {}));
}

TEST_CASE("LensIsUsable") {
    CHECK(LensIsUsable(Tilted()));
    CameraModel m = CameraModel::FromLens(2048, 1088, 8, 5.5);
    m.distortion = {-0.15, 0.08, 0.0005, -0.0005, 0};
    CHECK(LensIsUsable(m));
    m.distortion = {-1.5, 0, 0, 0, 0};
    CHECK_FALSE(LensIsUsable(m));
}

TEST_CASE("PoseHistory interpolates, carries on briefly and forgets") {
    using std::chrono::milliseconds;
    PoseHistory h;
    const auto t0 = PoseHistory::Clock::time_point{} + std::chrono::hours(1);
    CHECK_FALSE(h.Get(t0));
    for (int i = 0; i < 1000; ++i) h.Add(t0 + milliseconds(5 * i), {i * 0.001, -i * 0.002, 0.2, -0.4});
    const auto last = t0 + milliseconds(5 * 999);
    CHECK_FALSE(h.Get(t0));
    CHECK(h.Get(last - milliseconds(12))->yaw == Approx(0.999 - 0.0024));
    CHECK(h.Get(last + milliseconds(10))->pitch == Approx(-1.998 - 0.004));
    CHECK_FALSE(h.Get(last + milliseconds(31)));
    h.Clear();
    CHECK_FALSE(h.Get(last));
}
