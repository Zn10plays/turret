#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "turret/core/config.h"

using namespace turret;
using Catch::Matchers::ContainsSubstring;

TEST_CASE("shipped config files load") {
    const Config real = LoadConfig(TURRET_SOURCE_DIR "/config/turret.yaml");
    CHECK(real.motion.driver == "moteus");
    CHECK(real.motion.check_position);
    CHECK(real.motion.position_file == "/var/lib/turret/position");
    CHECK(real.motion.gimbal.yaw.motor_id == 2);
    CHECK(real.motion.gimbal.yaw.can_bus == 1);
    CHECK(real.motion.gimbal.pitch.motor_id == 1);
    CHECK(real.motion.gimbal.pitch.can_bus == 3);
    const Config dev = LoadConfig(TURRET_SOURCE_DIR "/config/dev.yaml");
    CHECK(dev.motion.driver == "sim");
    CHECK(dev.cameras.driver == "sim");
    CHECK(dev.web.port != real.web.port);
}

TEST_CASE("empty config gives safe defaults") {
    const Config c = ParseConfig("");
    CHECK(c.motion.gimbal.yaw.max_rev == 0.5);
    CHECK(c.cameras.presets.size() == 2);
}

TEST_CASE("bad config is rejected") {
    CHECK_THROWS_WITH(ParseConfig("motion: {yaw: {max_rev: 0.6}}"), ContainsSubstring("motion.yaw.max_rev"));
    CHECK_THROWS_WITH(ParseConfig("motion: {yaw: {min_rev: -3}}"), ContainsSubstring("min_rev"));
    CHECK_THROWS_WITH(ParseConfig("motion: {yaw: {max_rev: .nan}}"), ContainsSubstring("max_rev"));
    CHECK_THROWS_WITH(ParseConfig("motion: {yaw: {max_rve: 0.1}}"), ContainsSubstring("unknown key"));
    CHECK_THROWS_WITH(ParseConfig("motion: {yaw: {min_rev: 0.2, max_rev: 0.1}}"), ContainsSubstring("below"));
    CHECK_THROWS_WITH(ParseConfig("motion: {driver: servo}"), ContainsSubstring("driver"));
    CHECK_THROWS_WITH(ParseConfig("motion: {yaw: {motor_id: 1}}"), ContainsSubstring("same motor_id"));
    CHECK_THROWS_WITH(ParseConfig("motion: {pitch: {max_speed: 0.1, goto_speed: 0.2}}"), ContainsSubstring("goto_speed"));
    CHECK_THROWS_WITH(ParseConfig("motion: {max_slip_rev: 0.2}"), ContainsSubstring("max_slip_rev"));
    CHECK_THROWS_WITH(ParseConfig("motion: {teleop: {yaw: {deadzone: 0}}}"), ContainsSubstring("deadzone"));
    CHECK_THROWS_WITH(ParseConfig("web: {port: hello}"), ContainsSubstring("wrong type"));
    CHECK_THROWS_WITH(ParseConfig("cameras: {default_preset: nope}"), ContainsSubstring("nope"));
    CHECK_THROWS(ParseConfig("web: [1, 2"));
}
