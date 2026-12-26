#include <catch2/catch_test_macros.hpp>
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
