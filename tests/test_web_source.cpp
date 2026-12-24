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
