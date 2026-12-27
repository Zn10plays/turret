#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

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

// ---------------------------------------------------------------------
// Aim: a target that moves
// ---------------------------------------------------------------------

namespace {
struct Armed : Rig {
    Armed() { g.Initialize(); g.Arm(); Run(0.05); }
    // What would be left if the axis stopped now.
    double Rest() {
        const auto& y = g.yaw();
        return y.position + y.velocity * std::abs(y.velocity) / (2 * cfg.yaw.accel_limit);
    }
};
}  // namespace

TEST_CASE("mouse: the axis goes where the aim point was moved, and holds there") {
    Armed r;
    for (int i = 0; i < 10; ++i) { r.g.NudgeAim(0.005, -0.002); r.Run(0.015); }
    CHECK(r.g.yaw().control == ControlMode::Aim);
    CHECK(std::string(ToString(r.g.yaw().control)) == "aim");
    CHECK(r.g.yaw().target == Approx(0.05));
    r.Run(1);
    CHECK(r.g.yaw().control == ControlMode::Hold);
    CHECK(r.g.yaw().position == Approx(0.05).margin(0.0005));
    CHECK(r.g.pitch().position == Approx(-0.02).margin(0.0005));
    // Small steps add up; none is swallowed by holding in between.
    for (int i = 0; i < 100; ++i) { r.g.NudgeAim(0.0002, 0); r.Run(0.05); }
    CHECK(r.g.yaw().position == Approx(0.07).margin(0.0005));
}

TEST_CASE("mouse: an axis that was not nudged finishes its Goto") {
    Armed r;
    r.g.SetTarget(0.3, 0.1);
    r.Run(0.2);
    r.g.NudgeAim(0.001, 0);
    r.Run(3);
    CHECK(r.g.pitch().position == Approx(0.1).margin(0.003));
    CHECK(r.g.yaw().position < 0.15);
}

TEST_CASE("mouse: taking over a moving axis starts where it would come to rest") {
    Armed r;
    const bool stream = GENERATE(false, true);
    r.g.SetTarget(-0.3, 0);                // room to get up to speed
    r.Run(3);
    for (int i = 0; i < 80; ++i) {
        if (stream) r.g.SetAim(-0.3 + i * 0.005, 0, 1.0, 0);
        else r.g.SetVelocity(1.0, 0);
        r.g.Update();
    }
    REQUIRE(r.g.yaw().velocity > 0.85);
    r.g.Brake();
    r.g.NudgeAim(1e-6, 0);
    const double rest = r.Rest();
    double before = r.g.yaw().position, back = 0;
    for (int i = 0; i < 200; ++i) {
        r.g.Update();
        back = std::max(back, before - r.g.yaw().position);
        before = r.g.yaw().position;
    }
    CHECK(back < 0.001);  // does not turn round
    // The stop begins a cycle later, and until then it may still speed up.
    CHECK(before == Approx(rest).margin(0.01));
}

TEST_CASE("mouse: a wild flick is followed no further than the lead") {
    Armed r;
    const double sign = GENERATE(1.0, -1.0);
    double ahead = 0;
    for (int i = 0; i < 60; ++i) {
        r.g.NudgeAim(sign * 0.4, 0);
        r.g.Update();
        ahead = std::max(ahead, std::abs(r.g.yaw().target - r.g.yaw().position));
        CHECK(std::abs(r.g.yaw().velocity) <= r.cfg.yaw.max_speed * 1.001);
    }
    CHECK(ahead > 0.075);
    CHECK(ahead < r.cfg.aim_max_lead_rev + 0.006);
    const double stopped = r.g.yaw().position;
    r.Run(1);
    CHECK(std::abs(r.g.yaw().position - stopped) < r.cfg.aim_max_lead_rev + 0.006);
    CHECK(std::abs(r.g.yaw().velocity) < 1e-6);
    CHECK(r.g.armed());
}

TEST_CASE("mouse: from inside the margin nothing is pushed back in, nor further out") {
    Armed r;
    r.g.SetTarget(0.5, 0);
    r.Run(3);
    REQUIRE(r.g.yaw().position == Approx(0.5).margin(0.002));
    r.g.NudgeAim(0.01, 0);
    r.Run(0.5);
    CHECK(r.g.yaw().target == Approx(0.5));
    r.g.NudgeAim(-0.03, 0);
    r.Run(0.5);
    CHECK(r.g.yaw().position == Approx(0.47).margin(0.001));
    r.g.NudgeAim(0.05, 0);
    r.Run(1);
    CHECK(r.g.yaw().position == Approx(0.49).margin(0.002));
}

TEST_CASE("tracker: follows a moving target closely, at up to full speed") {
    struct Delayed : MotorBus {   // an axis that lags 15 ms behind its controller
        SimMotorBus sim{1.0 / 200};
        std::vector<std::vector<MotorReply>> late;
        void Cycle(const std::vector<MotorCommand>& c, std::vector<MotorReply>* out) override {
            std::vector<MotorReply> now;
            sim.Cycle(c, &now);
            late.push_back(now);
            if (late.size() > 4) late.erase(late.begin());
            *out = late.front();
            for (size_t i = 0; i < out->size(); ++i) (*out)[i].mode = now[i].mode;
        }
    };
    Rig direct;
    Delayed bus;
    Gimbal lagging(direct.cfg, bus);
    const bool lag = GENERATE(false, true);
    Gimbal& g = lag ? lagging : direct.g;
    const double speed = GENERATE(0.1, 0.5, 0.95);
    REQUIRE(g.Initialize());
    g.Arm();
    // A sine with this peak speed, and an acceleration the axes can do.
    const double w = std::min(speed / 0.35, 0.6 * 4.0 / speed), size = speed / w;
    const double pitch_scale = 0.3;
    double worst = 0;
    for (int i = 0; i < 200 * 12; ++i) {
        const double a = w * i / 200.0;
        g.SetAim(size * std::sin(a), pitch_scale * size * std::sin(a), speed * std::cos(a),
                 pitch_scale * speed * std::cos(a));
        g.Update();
        INFO(g.fault_message());
        REQUIRE(g.armed());
        REQUIRE(g.yaw().control == ControlMode::Aim);
        if (i > 300) worst = std::max(worst, std::abs(size * std::sin(a) - g.yaw().position));
    }
    INFO("speed " << speed << " lag " << lag);
    CHECK(worst < speed * (lag ? 0.025 : 0.01) + 0.0005);
}

TEST_CASE("tracker: when the stream stops the axes brake and hold") {
    Armed r;
    double t = 0;
    for (; t < 0.6; t += 0.005) { r.g.SetAim(-0.2 + 0.5 * t, 0.2 * t, 0.5, 0.2); r.g.Update(); }
    REQUIRE(r.g.yaw().velocity == Approx(0.5).margin(0.01));
    const double from = r.g.yaw().position;
    const bool nonsense = GENERATE(false, true);
    for (int i = 0; i < 200; ++i) {
        if (nonsense) r.g.SetAim(std::nan(""), 0, 0.5, 0.2);
        r.g.Update();
    }
    CHECK(r.g.yaw().control == ControlMode::Hold);
    CHECK(r.g.yaw().velocity == Approx(0).margin(1e-6));
    CHECK(r.g.yaw().position - from < 0.5 * 0.5 / (2 * 4.0) + 0.5 * 0.006);
    CHECK(r.g.armed());
}

TEST_CASE("tracker: a target beyond a limit is waited for at the edge") {
    Armed r;
    const auto show = [&](double at, double v) { r.g.SetAim(at, 0, v, 0); r.g.Update(); };
    double at = 0;
    for (; at < 0.9; at += 0.004) {
        show(at, 0.8);
        REQUIRE(r.g.yaw().position <= 0.4905);
        REQUIRE(r.g.yaw().target <= 0.49 + 1e-9);
    }
    CHECK(r.g.yaw().position == Approx(0.49).margin(0.002));
    for (; at > 0.5; at -= 0.004) show(at, -0.8);
    CHECK(r.g.yaw().position == Approx(0.49).margin(0.002));
    // Back in the open it has caught up. Close to a limit it may lag.
    for (; at > -0.2; at -= 0.004) show(at, -0.8);
    CHECK(r.g.yaw().position == Approx(at + 0.004).margin(0.005));
}

TEST_CASE("a blocked axis trips in Aim mode too") {
    Armed r;
    const int kind = GENERATE(0, 1, 2);
    r.bus.SetBlocked(2, true);
    for (int i = 0; i < 600 && r.g.armed(); ++i) {
        if (kind == 0 && i % 3 == 0) r.g.NudgeAim(0.002, 0);        // a mouse that keeps pushing
        if (kind == 1) r.g.SetAim(0.3 * i / 200.0, 0, 0.3, 0);      // a target that moves on
        if (kind == 2) r.g.SetAim(0.4, 0, 0, 0);                    // one far away
        r.g.Update();
        // Where moteus steers to is what it would jump to, once free.
        REQUIRE(r.bus.Get(2).position == 0.0);
    }
    CHECK_FALSE(r.g.armed());
    CHECK_THAT(r.g.fault_message(), Catch::Matchers::ContainsSubstring("yaw is not following"));
    r.bus.SetBlocked(2, false);
    r.Run(1);
    CHECK(r.bus.Get(2).position == 0.0);
}

TEST_CASE("an axis that comes free while aiming jumps at most by the slip limit plus braking") {
    Armed r;
    const int cycles = GENERATE(20, 40, 60, 80);
    r.bus.SetBlocked(2, true);
    for (int i = 0; i < cycles; ++i) { r.g.NudgeAim(0.05, 0); r.g.Update(); }
    r.bus.SetBlocked(2, false);
    double peak = 0;
    for (int i = 0; i < 200; ++i) { r.g.Update(); peak = std::max(peak, std::abs(r.bus.Get(2).position)); }
    CHECK(peak < r.cfg.max_slip_rev + r.cfg.aim_max_lead_rev);
}

TEST_CASE("leaving Aim") {
    Armed r;
    for (int i = 0; i < 60; ++i) { r.g.SetAim(0.4, 0.2, 0.3, 0); r.g.Update(); }
    REQUIRE(r.g.yaw().velocity > 0.5);
    SECTION("by stick, also against a limit") {
        r.g.SetVelocity(-0.3, 0.1);
        r.Run(0.5);
        CHECK(r.g.yaw().control == ControlMode::Velocity);
        CHECK(r.g.yaw().velocity == Approx(-0.3).margin(0.01));
    }
    SECTION("by Goto") {
        r.g.SetTarget(-0.1, 0);
        r.Run(3);
        CHECK(r.g.yaw().position == Approx(-0.1).margin(0.003));
    }
    SECTION("by Brake") {
        const double rest = r.Rest();
        r.g.NudgeAim(0.3, 0);  // voided by it
        r.g.Brake();
        r.Run(1);
        CHECK(r.g.yaw().control == ControlMode::Hold);
        CHECK(r.g.yaw().position == Approx(rest).margin(0.006));
    }
    SECTION("by Disarm: nothing of it is left at the next Arm") {
        r.g.Disarm();
        r.Run(0.1);
        const double at = r.g.yaw().position;
        r.g.NudgeAim(0.05, 0.05);
        r.g.SetAim(0.3, 0.3, 0.2, 0.2);
        r.Run(0.1);
        r.g.Arm();
        r.Run(1);
        CHECK(r.g.armed());
        CHECK(r.g.yaw().position == at);
    }
    CHECK(r.g.armed());
}

TEST_CASE("Aim ignores nonsense") {
    Armed r;
    r.g.NudgeAim(std::nan(""), 0.1);
    r.g.NudgeAim(0, INFINITY);
    r.Run(0.2);
    CHECK(r.g.pitch().position == 0.0);
    for (int i = 0; i < 100; ++i) { r.g.SetAim(0.05, 0.05, std::nan(""), INFINITY); r.g.Update(); }
    CHECK(r.g.armed());
    CHECK(r.g.yaw().position == Approx(0.05).margin(0.001));
    for (int i = 0; i < 100; ++i) { r.g.SetAim(0.05, 0.05, 1e300, -1e300); r.g.Update(); }
    CHECK(std::abs(r.g.yaw().velocity) <= 1.001);
    CHECK(r.g.armed());
}

TEST_CASE("Aim holds the limits, without trips, at the extremes the config allows") {
    const double rate = GENERATE(100.0, 500.0);
    const double speed = GENERATE(0.05, 2.0);
    const double accel = GENERATE(0.5, 20.0);
    const double margin = GENERATE(0.005, 0.1);
    const double lead = GENERATE(0.01, 0.2);
    GimbalConfig cfg = ParseConfig("").motion.gimbal;
    cfg.control_rate_hz = rate;
    cfg.soft_limit_margin_rev = margin;
    cfg.aim_max_lead_rev = lead;
    for (AxisConfig* a : {&cfg.yaw, &cfg.pitch}) {
        a->max_speed = a->goto_speed = speed;
        a->accel_limit = accel;
    }
    cfg.pitch.min_rev = -0.02;   // less than the margins need
    cfg.pitch.max_rev = 0.05;
    SimMotorBus bus(1.0 / rate);
    Gimbal g(cfg, bus);
    g.Initialize();
    g.Arm();
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> uniform(-1, 1);
    double peak = 0, at = 0, v = 0;
    int mode = 0;
    for (int i = 0; i < rate * 40; ++i) {
        if (uniform(rng) > 1 - 4 / rate) {   // twice a second something else
            mode = static_cast<int>((uniform(rng) + 1) * 2);
            v = uniform(rng) * 2.5;
            if (uniform(rng) > 0) at = uniform(rng) * 0.7;
        }
        at = std::clamp(at + v / rate, -0.8, 0.8);
        if (mode == 0) g.SetAim(at, at, v, v);
        if (mode == 1) g.NudgeAim(v / 20, v / 20);
        if (mode == 2) g.SetVelocity(v, v); else g.SetVelocity(0, 0);
        if (mode == 0) g.SetAim(at, at, v, v);
        g.Update();
        peak = std::max(peak, std::abs(g.yaw().position));
        INFO("rate " << rate << " speed " << speed << " accel " << accel << " margin " << margin
             << " lead " << lead << " t " << i / rate << ": " << g.fault_message());
        REQUIRE(g.armed());
        REQUIRE(std::abs(g.yaw().position) <= 0.5);
        REQUIRE(g.pitch().position <= 0.05);
        REQUIRE(g.pitch().position >= -0.02);
    }
    if (speed > 1) CHECK(peak > 0.35);  // the slow ones do not get there in time
}

TEST_CASE("with an uneven loop and lost replies the axes stay inside, without trips") {
    struct Flaky : MotorBus {
        SimMotorBus sim{0.0001};   // time passes by Advance()
        bool deaf = false;
        void Cycle(const std::vector<MotorCommand>& c, std::vector<MotorReply>* out) override {
            sim.Cycle(c, out);
            if (deaf) out->clear();
        }
    } bus;
    const unsigned seed = GENERATE(1u, 2u, 3u, 4u);
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> uniform(0, 1);
    GimbalConfig cfg = ParseConfig("").motion.gimbal;
    Gimbal g(cfg, bus);
    g.Initialize();
    g.Arm();
    double t = 0;
    int deaf_for = 0;
    enum class By { Aim, Mouse, Stick };
    const By by = GENERATE(By::Aim, By::Mouse, By::Stick);
    // The stick has nowhere to stop by itself when this program stalls.
    const double most = by == By::Stick ? 0.498 : 0.492;
    for (int i = 0; i < 200 * 30; ++i) {
        const double dt = uniform(rng) < 0.01 ? 0.06 * uniform(rng) + 0.005 : 0.004 + 0.002 * uniform(rng);
        if (uniform(rng) < 0.005) deaf_for = static_cast<int>(uniform(rng) * 15);
        bus.deaf = deaf_for-- > 0;
        bus.sim.Advance(dt - 0.0001);
        t += dt;
        // Out past both limits and back, at 0.9 rev/s.
        const double phase = std::fmod(t, 4.0);
        const double at = phase < 2 ? 0.9 - 0.9 * phase : 0.9 * (phase - 2) - 0.9, v = phase < 2 ? -0.9 : 0.9;
        if (by == By::Mouse) g.NudgeAim(v * dt, v * dt);
        else if (by == By::Aim) g.SetAim(at, at, v, v);
        else g.SetVelocity(v, v);
        g.Update(dt);
        INFO("seed " << seed << " t " << t << ": " << g.fault_message());
        REQUIRE(g.armed());
        REQUIRE(std::abs(bus.sim.Get(2).position) <= most);
        REQUIRE(std::abs(bus.sim.Get(1).position) <= most);
    }
}

TEST_CASE("a target moving outward when the program dies does not carry the axis past the limit") {
    const double die_at = GENERATE(0.3, 0.4, 0.44, 0.47);
    Armed r;
    double at = -0.2;
    for (; at < die_at; at += 0.0045) { r.g.SetAim(at, 0, 0.9, 0); r.g.Update(); }
    r.bus.Advance(0.09);  // the watchdog is about to act
    CHECK(r.bus.Get(2).position > at - 0.02);
    CHECK(r.bus.Get(2).position <= 0.491);
}

TEST_CASE("a target that is as fast as the axis and jumps back does not trip it") {
    Armed r;
    const double fast = 1.2 * r.cfg.pitch.max_speed;
    double at = -0.3;
    r.g.SetTarget(0, at);
    r.Run(4);
    for (; at < 0.2; at += fast / 200) { r.g.SetAim(0, at, 0, fast); r.g.Update(); }
    for (int i = 0; i < 200; ++i) { r.g.SetAim(0, at - 0.3, 0, fast); r.g.Update(); }
    INFO(r.g.fault_message());
    CHECK(r.g.armed());
}

TEST_CASE("the simulated motor treats a moving target like moteus") {
    SimMotorBus bus(0.005);
    std::vector<MotorReply> replies;
    MotorCommand c;
    c.id = 1;
    bus.Cycle({c}, &replies);
    c.kind = MotorCommand::Kind::Position;
    c.position = 0.1;
    c.velocity = 0.2;
    c.velocity_limit = 1;
    c.accel_limit = 2;
    c.watchdog_s = 0;
    bus.Cycle({c}, &replies);
    // Speeds up at the limit, catches the target up while it moves on, and is as
    // fast as the target when it gets there.
    bus.Advance(0.05);
    CHECK(bus.Get(1).velocity == Approx(0.1).margin(0.001));
    double peak = 0;
    for (int i = 0; i < 200; ++i) { bus.Advance(0.005); peak = std::max(peak, bus.Get(1).velocity); }
    CHECK(peak > 0.45);
    CHECK(bus.Get(1).velocity == Approx(0.2));
    CHECK(bus.Get(1).position == Approx(0.1 + 0.2 * 1.05).margin(0.002));
    // Nothing stops it there: only new commands or the watchdog do.
    bus.Advance(1);
    CHECK(bus.Get(1).position == Approx(0.1 + 0.2 * 2.05).margin(0.002));
}

TEST_CASE("pitch: a restart that moves the reading by its own step is noticed") {
    Rig r;
    r.bus.SetPosition(1, 0.1);
    r.g.Initialize();
    r.Run(0.1);
    REQUIRE(r.g.TakePositionLost().empty());
    r.bus.Restart(1, 0.1);
    r.Run(0.01);
    const PositionLost lost = r.g.TakePositionLost();
    CHECK_THAT(lost.pitch, Catch::Matchers::ContainsSubstring("pitch position jumped"));
    CHECK(lost.yaw.empty());
}
