#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <cmath>

#include "turret/input/arbiter.h"

using namespace turret;
using namespace std::chrono_literals;
using Type = MotionCommand::Type;

namespace {
MotionCommand Cmd(Type t, SourceId s) {
    MotionCommand c;
    c.type = t;
    c.source = s;
    return c;
}

SourceInput Connected() {
    SourceInput in;
    in.connected = true;
    return in;
}

// PS4, web, tracker; all connected and idle to begin with. 5 ms per step.
struct Rig {
    Arbiter a{{SourceId::Ps4, SourceId::Web, SourceId::Tracker}, 5.0};
    Arbiter::Clock::time_point t{1000s};
    std::vector<SourceInput> in = std::vector<SourceInput>(3, Connected());
    bool armed = false;
    SourceInput& ps4 = in[0];
    SourceInput& web = in[1];
    SourceInput& tracker = in[2];

    Arbiter::Decision Step(std::vector<MotionCommand> cmds = {}) {
        t += 5ms;
        const auto d = a.Step(t, in, cmds, armed);
        if (d.disarm) armed = false;
        for (const auto& c : d.commands) if (c.type == Type::Arm) armed = true;
        return d;
    }
    Arbiter::Decision Run(std::chrono::milliseconds d) {
        Arbiter::Decision last;
        for (auto end = t + d; t < end;) last = Step();
        return last;
    }
    void ArmBy(SourceId s) {
        Step();
        const auto d = Step({Cmd(Type::Arm, s)});
        REQUIRE(armed);
        REQUIRE(d.active == s);
    }
};
}  // namespace

TEST_CASE("moving makes a source active, PS4 takes over at once") {
    Rig r;
    r.ArmBy(SourceId::Web);
    r.web.yaw_vel = 0.3;
    CHECK(r.Step().yaw_vel == 0.3);
    r.ps4.pitch_vel = -0.1;
    const auto d = r.Step();
    CHECK(d.active == SourceId::Ps4);
    CHECK(d.yaw_vel == 0);  // the web's jog is gone, not mixed in
    CHECK(d.pitch_vel == -0.1);
    CHECK(d.brake);         // and so is whatever Goto it had running
}

TEST_CASE("a lower priority waits until the higher one has been still for 0.5 s") {
    Rig r;
    r.ArmBy(SourceId::Ps4);
    r.ps4.yaw_vel = 0.2;
    r.Step();
    r.web.yaw_vel = -0.3;
    CHECK(r.Step().yaw_vel == 0.2);
    CHECK(r.Step({Cmd(Type::Home, SourceId::Web)}).commands.empty());
    r.ps4.yaw_vel = 0;
    auto d = r.Run(490ms);
    CHECK(d.active == SourceId::Ps4);
    CHECK(d.yaw_vel == 0);
    d = r.Run(20ms);
    CHECK(d.active == SourceId::Web);
    CHECK(d.yaw_vel == -0.3);
}

TEST_CASE("Home and Goto make a source active; not armed they are dropped") {
    Rig r;
    CHECK(r.Step({Cmd(Type::Home, SourceId::Web)}).commands.empty());
    r.ArmBy(SourceId::Ps4);
    const auto d = r.Step({Cmd(Type::Goto, SourceId::Web)});
    REQUIRE(d.commands.size() == 1);
    CHECK(d.active == SourceId::Web);
    r.ps4.yaw_vel = 0.1;
    CHECK(r.Step().brake);
}

TEST_CASE("active source lost: stop at once, disarm after the timeout") {
    Rig r;
    r.ArmBy(SourceId::Web);
    r.web.yaw_vel = 0.3;
    r.Step();
    r.web.connected = false;  // still claims a velocity
    auto d = r.Step();
    CHECK(d.yaw_vel == 0);
    CHECK(d.brake);
    CHECK(d.active == SourceId::None);
    r.Run(4900ms);
    CHECK(r.armed);
    r.Run(120ms);
    CHECK_FALSE(r.armed);
}

TEST_CASE("losing a source that is not active changes nothing") {
    Rig r;
    r.ArmBy(SourceId::Web);
    r.ps4.connected = false;
    r.Run(8s);
    CHECK(r.armed);
}

TEST_CASE("reconnecting neither resumes motion nor stops the timer") {
    Rig r;
    r.ArmBy(SourceId::Ps4);
    r.ps4.yaw_vel = 0.2;
    r.Step();
    r.ps4.connected = false;
    r.Run(1s);
    r.ps4.connected = true;  // stick still held over
    CHECK(r.Run(1s).yaw_vel == 0);
    CHECK(r.Step().active == SourceId::None);
    SECTION("letting go and moving again does") {
        r.ps4.yaw_vel = 0;
        r.Step();
        r.ps4.yaw_vel = 0.1;
        CHECK(r.Step().yaw_vel == 0.1);
        r.Run(6s);
        CHECK(r.armed);
    }
    SECTION("staying put disarms") {
        r.Run(3100ms);
        CHECK_FALSE(r.armed);
    }
}

TEST_CASE("another source can carry on after a loss") {
    Rig r;
    r.ArmBy(SourceId::Ps4);
    r.ps4.connected = false;
    r.Run(3s);
    SECTION("by moving") { r.web.pitch_vel = 0.1; CHECK(r.Step().active == SourceId::Web); }
    SECTION("by arming") { CHECK(r.Step({Cmd(Type::Arm, SourceId::Web)}).active == SourceId::Web); }
    r.Run(6s);
    CHECK(r.armed);
}

TEST_CASE("armed with nobody active also times out") {
    Rig r;
    r.armed = true;
    r.Run(4900ms);
    CHECK(r.armed);
    r.Run(200ms);
    CHECK_FALSE(r.armed);
}

TEST_CASE("disarm is for everyone and wins") {
    Rig r;
    r.ArmBy(SourceId::Ps4);
    r.ps4.yaw_vel = 0.2;
    r.Step();
    for (auto cmds : {std::vector{Cmd(Type::Disarm, SourceId::Web), Cmd(Type::Arm, SourceId::Ps4)},
                      std::vector{Cmd(Type::Arm, SourceId::Ps4), Cmd(Type::Disarm, SourceId::None)}}) {
        r.armed = true;
        const auto d = r.Step(cmds);
        CHECK(d.disarm);
        CHECK(d.commands.empty());
        CHECK(d.yaw_vel == 0);
        CHECK_FALSE(r.armed);
    }
}

TEST_CASE("a stick held while arming does not count until it was released") {
    Rig r;
    r.Step();
    r.web.yaw_vel = 0.4;
    r.Step();
    auto d = r.Step({Cmd(Type::Arm, SourceId::Web)});
    REQUIRE(r.armed);
    CHECK(d.yaw_vel == 0);
    CHECK(r.Run(1s).yaw_vel == 0);
    r.web.yaw_vel = 0;
    r.Step();
    r.web.yaw_vel = 0.4;
    CHECK(r.Step().yaw_vel == 0.4);
}

TEST_CASE("arm is refused with a reason") {
    Rig r;
    r.Step();
    r.web.connected = false;
    CHECK_FALSE(r.Step({Cmd(Type::Arm, SourceId::Web)}).arm_refused.empty());
    CHECK_FALSE(r.Step({Cmd(Type::Arm, SourceId::None)}).arm_refused.empty());
    r.ps4.yaw_vel = 0.1;
    CHECK_FALSE(r.Step({Cmd(Type::Arm, SourceId::Tracker)}).arm_refused.empty());
    CHECK_FALSE(r.armed);
}

TEST_CASE("invalid velocities count as zero") {
    Rig r;
    r.ArmBy(SourceId::Web);
    r.ps4.yaw_vel = std::nan("");
    r.ps4.pitch_vel = INFINITY;
    const auto d = r.Step();
    CHECK(d.active == SourceId::Web);
    CHECK(d.yaw_vel == 0);
}

// ---------------------------------------------------------------------
// Mouse, tracker, trigger
// ---------------------------------------------------------------------

namespace {
using Kind = SourceInput::Kind;

void AimAt(SourceInput& in, double yaw, double pitch) {
    in.kind = Kind::Aim;
    in.yaw = yaw;
    in.pitch = pitch;
    in.yaw_vel = 0.01;
}
void Rest(SourceInput& in) { in = Connected(); }
}  // namespace

TEST_CASE("a nudge is passed on, blocks lower sources and gives way to higher ones") {
    Rig r;
    r.ArmBy(SourceId::Web);
    r.web.kind = Kind::Nudge;
    r.web.yaw = 0.01;
    r.web.yaw_vel = 7;  // not a nudge's business
    auto d = r.Step();
    CHECK(d.kind == Kind::Nudge);
    CHECK(d.yaw == 0.01);
    CHECK(d.yaw_vel == 0);
    r.ps4.yaw_vel = 0.2;
    d = r.Step();
    CHECK(d.kind == Kind::Velocity);
    CHECK(d.yaw == 0);
    CHECK(d.yaw_vel == 0.2);
    CHECK(d.brake);
}

TEST_CASE("the tracker steers, and a person takes over for good") {
    Rig r;
    r.ArmBy(SourceId::Web);
    AimAt(r.tracker, 0.1, 0.05);
    auto d = r.Step();
    CHECK(d.active == SourceId::Tracker);
    CHECK(d.kind == Kind::Aim);
    CHECK(d.yaw == 0.1);
    CHECK(d.pitch == 0.05);
    CHECK(d.yaw_vel == 0.01);
    CHECK_FALSE(d.tracker_overridden);

    SECTION("by stick") { r.ps4.yaw_vel = 0.1; }
    SECTION("by mouse") { r.web.kind = Kind::Nudge; r.web.yaw = 0.001; }
    SECTION("by Home") {}
    d = r.ps4.moving() || r.web.moving() ? r.Step() : r.Step({Cmd(Type::Home, SourceId::Web)});
    CHECK(d.active != SourceId::Tracker);
    CHECK(d.brake);
    CHECK(d.kind != Kind::Aim);
    CHECK(d.tracker_overridden);
    Rest(r.ps4);
    Rest(r.web);
    for (int i = 0; i < 400; ++i) {
        d = r.Step();
        REQUIRE(d.active != SourceId::Tracker);
        REQUIRE_FALSE(d.tracker_overridden);  // told once
    }
    Rest(r.tracker);
    r.Step();
    AimAt(r.tracker, 0.2, 0);
    CHECK(r.Step().active == SourceId::Tracker);
}

TEST_CASE("a target chosen right after the stick was released waits, one chosen while it moves is refused") {
    Rig r;
    r.ArmBy(SourceId::Ps4);
    r.ps4.yaw_vel = 0.1;
    r.Step();
    const bool still_moving = GENERATE(false, true);
    if (!still_moving) r.ps4.yaw_vel = 0;
    AimAt(r.tracker, 0.1, 0);
    CHECK(r.Step().tracker_overridden == still_moving);
    r.ps4.yaw_vel = 0;
    CHECK((r.Run(600ms).active == SourceId::Tracker) == !still_moving);
}

TEST_CASE("the tracker does not resume after a disarm") {
    Rig r;
    r.ArmBy(SourceId::Web);
    AimAt(r.tracker, 0.1, 0);
    r.Step();
    SECTION("requested") { CHECK(r.Step({Cmd(Type::Disarm, SourceId::Web)}).tracker_overridden); }
    SECTION("a trip") { r.armed = false; CHECK(r.Step().tracker_overridden); }
    CHECK_FALSE(r.Step().tracker_overridden);
    const auto d = r.Step({Cmd(Type::Arm, SourceId::Web)});
    REQUIRE(r.armed);
    CHECK(d.kind == Kind::Velocity);
    CHECK(r.Run(2s).active == SourceId::Web);
}

TEST_CASE("the tracker needs a person: without one, nobody is in control") {
    Rig r;
    r.ps4.connected = false;
    r.ArmBy(SourceId::Web);
    AimAt(r.tracker, 0.1, 0);
    REQUIRE(r.Step().active == SourceId::Tracker);
    SECTION("another person is enough") {
        r.ps4.connected = true;
        r.Step();
        r.web.connected = false;
        r.Run(10s);
        CHECK(r.armed);
        CHECK(r.Step().active == SourceId::Tracker);
        return;
    }
    r.web.connected = false;
    auto d = r.Step();
    CHECK(d.active == SourceId::None);
    CHECK(d.brake);
    CHECK(d.kind == Kind::Velocity);
    CHECK(d.tracker_overridden);
    SECTION("disarms in time") {
        r.Run(4900ms);
        CHECK(r.armed);
        r.Run(120ms);
        CHECK_FALSE(r.armed);
    }
    SECTION("does not resume when the person returns") {
        r.Run(1s);
        r.web.connected = true;
        r.Run(1s);
        CHECK(r.Step().active == SourceId::None);
        r.Run(3100ms);
        CHECK_FALSE(r.armed);
    }
}

TEST_CASE("a tracker that disappears leaves the gimbal to the person") {
    Rig r;
    r.ArmBy(SourceId::Web);
    r.ps4.connected = false;
    AimAt(r.tracker, 0.1, 0);
    r.Step();
    r.tracker = {};
    const auto d = r.Step();
    CHECK(d.brake);
    CHECK(d.active == SourceId::Web);
    r.Run(10s);
    CHECK(r.armed);
}

TEST_CASE("the tracker stops when the person it works for leaves, whoever else is there") {
    Rig r;                                 // the PS4 controller lies on the table, connected
    r.ArmBy(SourceId::Web);
    r.tracker.person = SourceId::Web;
    r.Step();
    AimAt(r.tracker, 0.1, 0);
    REQUIRE(r.Run(1s).active == SourceId::Tracker);
    SECTION("the other one leaves: nothing happens") {
        r.ps4.connected = false;
        CHECK(r.Run(10s).active == SourceId::Tracker);
        CHECK(r.armed);
    }
    SECTION("its person leaves") {
        r.web.connected = false;
        const auto d = r.Step();
        CHECK(d.brake);
        CHECK(d.tracker_overridden);
        CHECK(d.active == SourceId::None);
        r.Run(4900ms);
        CHECK(r.armed);
        r.Run(200ms);
        CHECK_FALSE(r.armed);
    }
    SECTION("the target is gone: its person has the gimbal") {
        r.tracker = {};
        CHECK(r.Step().active == SourceId::Web);
    }
}

TEST_CASE("the tracker cannot arm") {
    Rig r;
    r.Step();
    const auto d = r.Step({Cmd(Type::Arm, SourceId::Tracker)});
    CHECK(d.commands.empty());
    CHECK_FALSE(d.arm_refused.empty());
}

TEST_CASE("an invalid target is not followed, and is no sign of rest") {
    Rig r;
    r.ArmBy(SourceId::Web);
    AimAt(r.tracker, std::nan(""), 0);
    CHECK(r.Step().kind == Kind::Velocity);
    AimAt(r.tracker, 0.1, 0);
    CHECK_FALSE(r.Step().active == SourceId::Tracker);
    Rest(r.tracker);
    r.Step();
    AimAt(r.tracker, 0.1, 0);
    r.tracker.yaw_vel = INFINITY;
    const auto d = r.Step();
    CHECK(d.active == SourceId::Tracker);
    CHECK(d.yaw_vel == 0);
}

TEST_CASE("trigger: a person fires, whoever steers") {
    Rig r;
    r.ArmBy(SourceId::Web);
    AimAt(r.tracker, 0.1, 0);
    r.tracker.trigger = 1;
    auto d = r.Step();
    REQUIRE(d.active == SourceId::Tracker);
    CHECK(d.trigger == 0);  // never the tracker's
    r.web.trigger = 0.4;
    d = r.Step();
    CHECK(d.trigger == 0.4);
    CHECK(d.trigger_source == SourceId::Web);
    CHECK(d.active == SourceId::Tracker);  // pressing does not take over
    r.ps4.trigger = 3;
    d = r.Step();
    CHECK(d.trigger == 1);
    CHECK(d.trigger_source == SourceId::Ps4);
    r.ps4.trigger = 0;
    CHECK(r.Step().trigger_source == SourceId::Web);
    r.web.trigger = std::nan("");
    CHECK(r.Step().trigger == 0);
    r.web.trigger = -1;
    CHECK(r.Step().trigger == 0);
}

TEST_CASE("trigger: held while arming or connecting it does nothing until released") {
    Rig r;
    r.Step();
    r.web.trigger = 1;
    CHECK(r.Step().trigger == 0);  // not armed
    CHECK(r.Step({Cmd(Type::Arm, SourceId::Web)}).trigger == 0);
    REQUIRE(r.armed);
    CHECK(r.Run(1s).trigger == 0);
    r.web.trigger = std::nan("");  // not a release
    r.Step();
    r.web.trigger = 1;
    CHECK(r.Step().trigger == 0);
    r.ps4.trigger = 0.5;  // the other one is not affected
    CHECK(r.Step().trigger_source == SourceId::Ps4);
    r.ps4.trigger = 0;
    r.web.trigger = 0;
    r.Step();
    r.web.trigger = 1;
    CHECK(r.Step().trigger == 1);

    SECTION("connection lost and back") {
        r.web.connected = false;
        CHECK(r.Step().trigger == 0);
        r.web.connected = true;
        CHECK(r.Run(100ms).trigger == 0);
    }
    SECTION("disarmed and armed again") {
        CHECK(r.Step({Cmd(Type::Disarm, SourceId::Ps4)}).trigger == 0);
        CHECK(r.Step({Cmd(Type::Arm, SourceId::Web)}).trigger == 0);
        REQUIRE(r.armed);
        CHECK(r.Run(100ms).trigger == 0);
    }
    r.web.trigger = 0;
    r.Step();
    r.web.trigger = 1;
    CHECK(r.Step().trigger == 1);
}

TEST_CASE("trigger: off when nobody is in control and the gimbal disarms") {
    Rig r;
    r.ArmBy(SourceId::Ps4);
    r.Step();
    r.ps4.connected = false;
    r.web.trigger = 1;  // connected, pressing, but not steering
    CHECK(r.Run(4900ms).trigger == 1);
    while (r.armed) {
        const auto d = r.Step();
        if (d.disarm) CHECK(d.trigger == 0);
    }
}
