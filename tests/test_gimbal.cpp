#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <algorithm>
#include <cmath>
#include <limits>

#include "turret/core/config.h"
#include "turret/motion/gimbal.h"
#include "turret/motion/sim_motor_bus.h"

using namespace turret;
using Catch::Approx;

namespace {
struct Rig {
    GimbalConfig cfg = ParseConfig("").motion.gimbal;
    SimMotorBus bus{1.0 / 200};
    Gimbal g{cfg, bus};
    void Run(double seconds) { for (int i = 0; i < seconds * 200; ++i) g.Update(); }
};
}  // namespace

TEST_CASE("starts disarmed and only sends stop") {
    Rig r;
    REQUIRE(r.g.Initialize());
    r.g.SetVelocity(1, 1);
    r.Run(0.5);
    CHECK_FALSE(r.g.armed());
    CHECK(r.bus.LastCommand(2).kind == MotorCommand::Kind::Stop);
    CHECK(r.bus.Get(2).position == 0.0);
}

TEST_CASE("full speed into every limit stops inside it") {
    for (double dir : {1.0, -1.0}) {
        Rig r;
        REQUIRE(r.g.Initialize());
        r.g.Arm();
        for (int i = 0; i < 200 * 6; ++i) {
            r.g.SetVelocity(dir * 100, dir * 100);
            r.g.Update();
            REQUIRE(std::abs(r.g.yaw().position) <= 0.5);
            REQUIRE(std::abs(r.g.pitch().position) <= 0.5);
        }
        CHECK(r.g.armed());
        CHECK(dir * r.g.yaw().position > 0.45);
        CHECK(dir * r.g.pitch().position > 0.45);
    }
}

TEST_CASE("limits in code cannot be widened") {
    GimbalConfig cfg = ParseConfig("").motion.gimbal;
    cfg.yaw.max_rev = 5;
    SimMotorBus bus(1.0 / 200);
    Gimbal g(cfg, bus);
    REQUIRE(g.Initialize());
    g.Arm();
    g.SetTarget(3, 0);
    for (int i = 0; i < 2000; ++i) g.Update();
    CHECK(g.yaw().position == Approx(0.5).margin(0.005));
}

TEST_CASE("release brakes then holds; home returns to zero") {
    Rig r;
    r.g.Initialize();
    r.g.Arm();
    r.g.SetVelocity(0.5, 0.2);
    r.Run(0.4);
    r.g.SetVelocity(0, 0);
    r.Run(1);
    CHECK(r.g.yaw().control == ControlMode::Hold);
    CHECK(std::abs(r.g.yaw().velocity) < 0.001);
    r.g.Home();
    r.Run(4);
    CHECK(r.g.yaw().position == Approx(0).margin(0.003));
    CHECK(r.g.pitch().position == Approx(0).margin(0.003));
}

TEST_CASE("trips") {
    Rig r;
    r.g.Initialize();
    r.g.Arm();
    r.Run(0.1);
    REQUIRE(r.g.armed());

    SECTION("motor fault") { r.bus.InjectFault(1, 33); r.Run(0.05); }
    SECTION("pushed past a limit") { r.bus.SetPosition(2, 0.6); r.Run(0.05); }
    SECTION("silent motor") { r.bus.SetSilent(1, true); r.Run(0.2); }
    SECTION("loop stalled past the watchdog") { r.bus.Advance(0.3); r.Run(0.05); }
    SECTION("invalid position") { r.bus.SetPosition(2, std::nan("")); r.Run(0.05); }

    CHECK_FALSE(r.g.armed());
    CHECK_FALSE(r.g.fault_message().empty());
    CHECK(r.bus.LastCommand(2).kind == MotorCommand::Kind::Stop);
}

TEST_CASE("arm is refused outside the limits or offline") {
    Rig r;
    r.bus.SetPosition(2, 0.8);
    r.g.Initialize();
    r.g.Arm();
    CHECK_FALSE(r.g.armed());
    CHECK_FALSE(r.g.fault_message().empty());

    Rig s;
    s.bus.SetSilent(1, true);
    CHECK_FALSE(s.g.Initialize());
    s.g.Arm();
    CHECK_FALSE(s.g.armed());
}

TEST_CASE("NaN commands are treated as stop") {
    Rig r;
    r.g.Initialize();
    r.g.Arm();
    r.g.SetVelocity(std::nan(""), std::numeric_limits<double>::infinity());
    r.g.SetTarget(std::nan(""), 0);
    r.Run(0.5);
    CHECK(r.g.armed());
    CHECK(r.g.yaw().position == 0.0);
}

TEST_CASE("a blocked axis trips early instead of lunging when it comes free") {
    Rig r;
    const bool go_to = GENERATE(false, true);
    r.g.Initialize();
    r.g.Arm();
    r.Run(0.1);
    r.bus.SetBlocked(2, true);
    if (go_to) r.g.SetTarget(0.45, 0);
    else r.g.SetVelocity(1.0, 0);
    r.Run(3);
    CHECK_FALSE(r.g.armed());
    CHECK_THAT(r.g.fault_message(), Catch::Matchers::ContainsSubstring("yaw is not following"));
    r.bus.SetBlocked(2, false);
    r.Run(1);
    CHECK(r.bus.Get(2).position == 0.0);
}

TEST_CASE("an axis that comes free before the trip moves at most the slip limit plus braking") {
    Rig r;
    r.g.Initialize();
    r.g.Arm();
    r.bus.SetBlocked(2, true);
    r.g.SetVelocity(0.5, 0);
    r.Run(0.2);
    REQUIRE(r.g.armed());
    REQUIRE(r.bus.Get(2).position == 0.0);
    r.bus.SetBlocked(2, false);
    r.g.SetVelocity(0, 0);
    double peak = 0;
    for (int i = 0; i < 200; ++i) {
        r.g.Update();
        peak = std::max(peak, std::abs(r.bus.Get(2).position));
    }
    const double braking = 0.5 * 0.5 / (2 * r.cfg.yaw.accel_limit);
    CHECK(peak < r.cfg.max_slip_rev + braking);
}

TEST_CASE("a controller restart trips and is reported") {
    Rig r;
    r.g.Initialize();
    r.g.Arm();
    r.Run(0.1);
    double from = 0;
    SECTION("reading a step off") { from = 0.25; }
    SECTION("same reading") {}
    r.g.SetTarget(from, 0);
    r.Run(3);
    REQUIRE(r.g.armed());
    CHECK(r.g.TakePositionLost().empty());
    r.bus.Restart(2, 0.125);
    r.Run(0.02);
    CHECK_FALSE(r.g.armed());
    CHECK_FALSE(r.g.TakePositionLost().empty());
    CHECK(r.g.TakePositionLost().empty());
}

TEST_CASE("running away faster than allowed trips") {
    struct Runaway : MotorBus {
        double velocity = 0, position = 0;
        void Cycle(const std::vector<MotorCommand>& c, std::vector<MotorReply>* out) override {
            out->clear();
            position += velocity / 200;
            for (const auto& cmd : c) {
                MotorReply m;
                m.id = cmd.id;
                m.mode = cmd.kind == MotorCommand::Kind::Stop ? motor_mode::kStopped : motor_mode::kPosition;
                if (cmd.id == 2) { m.velocity = velocity; m.position = position; }
                out->push_back(m);
            }
        }
    } bus;
    GimbalConfig cfg = ParseConfig("").motion.gimbal;
    Gimbal g(cfg, bus);
    g.Initialize();
    g.Arm();
    for (int i = 0; i < 20; ++i) g.Update();
    REQUIRE(g.armed());
    bus.velocity = 3;
    for (int i = 0; i < 4; ++i) g.Update();
    CHECK_FALSE(g.armed());
    CHECK_THAT(g.fault_message(), Catch::Matchers::ContainsSubstring("yaw too fast"));
}

TEST_CASE("limits hold, without trips, at the extremes the config allows") {
    const double rate = GENERATE(100.0, 500.0);
    const double speed = GENERATE(0.05, 2.0);
    const double accel = GENERATE(0.5, 20.0);
    const double margin = GENERATE(0.005, 0.1);
    GimbalConfig cfg = ParseConfig("").motion.gimbal;
    cfg.control_rate_hz = rate;
    cfg.soft_limit_margin_rev = margin;
    for (AxisConfig* a : {&cfg.yaw, &cfg.pitch}) {
        a->max_speed = a->goto_speed = speed;
        a->accel_limit = accel;
    }
    SimMotorBus bus(1.0 / rate);
    Gimbal g(cfg, bus);
    g.Initialize();
    g.Arm();
    double peak = 0;
    for (int i = 0; i < rate * 60; ++i) {
        const double t = i / rate;
        // Full stick into one limit, then the other; reversals in between.
        const double v = std::fmod(t, 40.0) < 20 ? 5 : -5;
        g.SetVelocity(std::fmod(t, 7.0) < 0.3 ? -v : v, v);
        g.Update();
        peak = std::max({peak, std::abs(g.yaw().position), std::abs(g.pitch().position)});
    }
    INFO("rate " << rate << " speed " << speed << " accel " << accel << " margin " << margin << ": " << g.fault_message());
    CHECK(g.armed());
    CHECK(peak <= 0.5);
    CHECK(peak > 0.35);
}
