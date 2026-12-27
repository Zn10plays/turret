#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include <cmath>
#include <random>

#include "turret/camera/device_clock.h"
#include "turret/track/direction_filter.h"

using namespace turret;
using namespace turret::track;
using namespace std::chrono_literals;
using Catch::Approx;

TEST_CASE("the filter learns the speed and smooths the noise") {
    std::mt19937 rng(1);
    const double sigma = 1e-4;                       // about a pixel
    std::normal_distribution<double> noise(0, sigma);
    DirectionFilter f;
    f.Reset({0.1, 0.05}, sigma);
    double simple = 0, ahead = 0, last = 0.1;
    for (int i = 1; i <= 240; ++i) {
        const double t = i / 120.0;
        const Angles now{0.1 + 0.05 * t, 0.05 - 0.02 * t};
        f.Predict(1 / 120.0);
        const double yaw = now.yaw + noise(rng), before = last;
        last = yaw;
        REQUIRE(f.Update({yaw, now.pitch + noise(rng)}, sigma));
        if (i < 60) continue;
        // What counts for the gimbal: where will it be in 20 ms?
        // Compared with a line through the last two measurements.
        const double truth = now.yaw + 0.02 * 0.05;
        ahead += std::pow(f.at().yaw + 0.02 * f.velocity().yaw - truth, 2);
        simple += std::pow(yaw + 0.02 * (yaw - before) * 120 - truth, 2);
    }
    CHECK(f.velocity().yaw == Approx(0.05).margin(0.01));
    CHECK(f.velocity().pitch == Approx(-0.02).margin(0.01));
    CHECK(std::sqrt(ahead) < 0.5 * std::sqrt(simple));
}

TEST_CASE("the filter follows a target that turns round") {
    DirectionFilter f;
    f.Reset({0, 0}, 5e-5);
    double worst = 0;
    for (int i = 1; i <= 600; ++i) {
        const double t = i / 120.0, x = 0.05 * std::sin(t);     // up to 0.05 rev/s, 0.05 rev/s^2
        f.Predict(1 / 120.0);
        REQUIRE(f.Update({x, 0}, 5e-5));
        if (i > 60) worst = std::max(worst, std::abs(f.at().yaw - x));
    }
    CHECK(worst < 5e-5);
}

TEST_CASE("outliers are refused, until they could be true") {
    DirectionFilter f;
    f.Reset({0, 0}, 1e-4);
    for (int i = 0; i < 100; ++i) { f.Predict(0.01); REQUIRE(f.Update({0, 0}, 1e-4)); }
    f.Predict(0.01);
    CHECK_FALSE(f.Update({0.01, 0}, 1e-4));
    CHECK(f.at().yaw == Approx(0).margin(1e-9));
    for (int i = 0; i < 100; ++i) f.Predict(0.01);
    CHECK(f.Update({0.01, 0}, 1e-4));
}

TEST_CASE("yaw goes on past half a turn, and pitch near the top") {
    DirectionFilter f;
    f.Reset({0.49, 0.2}, 1e-4);
    for (int i = 1; i <= 100; ++i) {
        f.Predict(0.01);
        REQUIRE(f.Update({std::remainder(0.49 + 0.0005 * i, 1.0), 0.2}, 1e-4));
    }
    CHECK(f.at().yaw == Approx(0.54).margin(1e-3));
    CHECK(f.velocity().yaw == Approx(0.05).margin(5e-3));
    // 0.2 rev up, a turn of the yaw axis moves the target only a third as far.
    CHECK(f.speed() == Approx(0.05 * std::cos(0.2 * 6.283185)).margin(2e-3));
}

TEST_CASE("a lost target is thought to stop") {
    DirectionFilter f;
    f.Reset({0, 0}, 1e-4);
    for (int i = 1; i <= 100; ++i) { f.Predict(0.01); f.Update({0.001 * i, 0}, 1e-4); }
    for (int i = 0; i < 300; ++i) f.Predict(0.01, 2.0);
    CHECK(f.velocity().yaw < 0.001);
    CHECK(f.at().yaw == Approx(0.1 + 0.1 / 2).margin(0.01));
}

namespace {
// A camera with its own clock: another zero, 60 ppm fast.
struct FakeCamera {
    using Clock = std::chrono::steady_clock;
    std::mt19937 rng{5};
    Clock::time_point start{1000s};
    double zero = 12345.0;
    // Sets when an image started, by the camera's clock, and when it arrived.
    void Shoot(double t, double delay, std::chrono::nanoseconds* stamp, Clock::time_point* arrival) const {
        *stamp = std::chrono::nanoseconds(std::llround((zero + t * (1 + 60e-6)) * 1e9));
        *arrival = start + std::chrono::nanoseconds(std::llround((t + delay) * 1e9));
    }
    double Error(Clock::time_point got, double t) const {
        return std::chrono::duration<double>(got - start).count() - t;
    }
};
}  // namespace

TEST_CASE("the camera's clock is mapped to ours") {
    FakeCamera cam;
    camera::DeviceClock clock;
    std::exponential_distribution<double> late(1 / 0.0015);   // on average 1.5 ms late
    const double known = 0.0046;                              // exposure and read-out
    double worst = 0;
    for (int i = 0; i < 120 * 600; ++i) {
        const double t = i / 120.0;
        // Now and then the computer is busy for a tenth of a second.
        const double delay = known + late(cam.rng) + (i % 1000 > 988 ? 0.1 : 0);
        std::chrono::nanoseconds stamp;
        FakeCamera::Clock::time_point arrival;
        cam.Shoot(t, delay, &stamp, &arrival);
        const double e = cam.Error(clock.ToHost(stamp, arrival, std::chrono::microseconds(4600)), t);
        if (i > 200) worst = std::max(worst, std::abs(e));
    }
    CHECK(worst < 0.0005);

    // The camera restarts: its clock begins at zero again.
    cam.zero = 0;
    std::chrono::nanoseconds stamp;
    FakeCamera::Clock::time_point arrival;
    cam.Shoot(601, known, &stamp, &arrival);
    CHECK(std::abs(cam.Error(clock.ToHost(stamp, arrival, std::chrono::microseconds(4600)), 601)) < 0.0005);
}
