#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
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
