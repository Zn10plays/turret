#include <catch2/catch_test_macros.hpp>
#include <cmath>

#include "turret/input/web_source.h"

using namespace turret;
using namespace std::chrono_literals;

TEST_CASE("one holder at a time") {
    WebSource w{TeleopConfig{}};
    CHECK_FALSE(w.Jog(1, 1, 0, false));
    CHECK(w.Acquire(1));
    CHECK_FALSE(w.Acquire(2));
    CHECK_FALSE(w.Jog(2, 1, 0, false));
    CHECK(w.Jog(1, 1, 0, false));
    CHECK(w.Acquire(2, true));
    CHECK_FALSE(w.Jog(1, 1, 0, false));
    CHECK_FALSE(w.Read(WebSource::Clock::now()).moving());  // old holder's jog is gone
    w.Release(1);  // not the holder: no effect
    CHECK(w.holder() == 2);
    w.ClientGone(2);
    CHECK(w.holder() == 0);
}

TEST_CASE("jog and client timeouts") {
    WebSource w{TeleopConfig{}, 300ms, 2000ms};
    w.Acquire(1);
    REQUIRE(w.Jog(1, 1, -1, false));
    const auto t = WebSource::Clock::now();
    CHECK(w.Read(t).yaw_vel > 0);
    CHECK(w.Read(t).pitch_vel < 0);
    const auto stale = w.Read(t + 350ms);
    CHECK_FALSE(stale.moving());
    CHECK(stale.connected);
    CHECK_FALSE(w.Read(t + 2100ms).connected);
    CHECK(w.holder() == 0);
}

TEST_CASE("bad and oversized values") {
    WebSource w{TeleopConfig{}};
    w.Acquire(1);
    CHECK_FALSE(w.Jog(1, std::nan(""), 0, false));
    w.Jog(1, 50, 0, false);
    CHECK(w.Read(WebSource::Clock::now()).yaw_vel <= 1.0);
}

TEST_CASE("mouse movement adds up and is handed over once") {
    WebSource w{TeleopConfig{}, 300ms, 2000ms};
    CHECK_FALSE(w.Aim(1, 0.01, 0));
    w.Acquire(1);
    CHECK(w.Aim(1, 0.01, 0));
    CHECK(w.Aim(1, 0.02, -0.01));
    CHECK_FALSE(w.Aim(1, std::nan(""), 0));
    const auto t = WebSource::Clock::now();
    auto in = w.Read(t);
    CHECK(in.kind == SourceInput::Kind::Nudge);
    CHECK(in.yaw == 0.03);
    CHECK(in.pitch == -0.01);
    CHECK_FALSE(w.Read(t).moving());
    // Not read for a while: too old to act on, and gone.
    w.Aim(1, 0.01, 0);
    CHECK_FALSE(w.Read(t + 400ms).moving());
    CHECK_FALSE(w.Read(t).moving());
    // Keys win over the mouse.
    w.Aim(1, 0.01, 0);
    w.Jog(1, 1, 0, false);
    in = w.Read(WebSource::Clock::now());
    CHECK(in.kind == SourceInput::Kind::Velocity);
    CHECK(in.yaw == 0);
    // Another browser does not inherit it.
    w.Jog(1, 0, 0, false);
    w.Aim(1, 0.01, 0);
    w.Acquire(2, true);
    CHECK_FALSE(w.Read(WebSource::Clock::now()).moving());
}

TEST_CASE("trigger must be repeated and ends with its holder") {
    WebSource w{TeleopConfig{}, 300ms, 2000ms};
    CHECK_FALSE(w.Trigger(1, 1));
    w.Acquire(1);
    CHECK(w.Trigger(1, 5));
    const auto t = WebSource::Clock::now();
    CHECK(w.Read(t).trigger == 1);
    CHECK_FALSE(w.Read(t).moving());
    CHECK(w.Read(t + 350ms).trigger == 0);
    CHECK_FALSE(w.Trigger(1, std::nan("")));
    w.Trigger(1, 0.5);
    CHECK_FALSE(w.Trigger(2, 1));
    w.Acquire(2, true);
    CHECK(w.Read(WebSource::Clock::now()).trigger == 0);
    w.Trigger(2, 0.5);
    w.Release(2);
    CHECK(w.Read(WebSource::Clock::now()).trigger == 0);
}
