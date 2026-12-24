#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>

#include "moteus.h"
#include "turret/motion/moteus_frames.h"

using namespace turret;
using Catch::Approx;
namespace moteus = mjbots::moteus;

namespace {
MotorCommand Position() {
    MotorCommand c;
    c.id = 2;
    c.bus = 3;
    c.kind = MotorCommand::Kind::Position;
    c.position = 0.25;
    c.velocity = -0.5;
    c.velocity_limit = 1.0;
    c.accel_limit = 4.0;
    c.max_torque = 0.75;
    c.watchdog_s = 0.1;
    return c;
}

// Independent reading of the register writes in a frame: register -> value.
std::map<int, double> Writes(const MoteusFrame& f) {
    std::map<int, double> out;
    for (size_t i = 0; i < f.size;) {
        const int op = f.data[i++];
        if (op >= 0x10) {  // query: count (maybe a byte of its own) and register
            if ((op & 3) == 0) ++i;
            ++i;
            continue;
        }
        int count = op & 3;
        if (count == 0) count = f.data[i++];
        int reg = f.data[i++];
        for (int n = 0; n < count; ++n, ++reg) {
            if ((op & 0x0c) == 0x0c) {
                float v;
                std::memcpy(&v, &f.data[i], 4);
                i += 4;
                out[reg] = v;
            } else {
                REQUIRE((op & 0x0c) == 0);
                out[reg] = static_cast<int8_t>(f.data[i++]);
            }
        }
    }
    return out;
}

void CheckSameFrame(const MoteusFrame& ours, const moteus::CanFdFrame& theirs) {
    CHECK(ours.arbitration_id == theirs.arbitration_id);
    CHECK(ours.reply_required == theirs.reply_required);
    CHECK(int(ours.expected_reply_size) == int(theirs.expected_reply_size));
    REQUIRE(int(ours.size) == int(theirs.size));
    CHECK(std::memcmp(ours.data, theirs.data, ours.size) == 0);
}

moteus::Controller TheirController() {
    moteus::Controller::Options o;
    o.id = 2;
    o.position_format.velocity_limit = moteus::kFloat;
    o.position_format.accel_limit = moteus::kFloat;
    o.position_format.maximum_torque = moteus::kFloat;
    o.position_format.watchdog_timeout = moteus::kFloat;
    return moteus::Controller(o);
}

MoteusFrame Reply(int id, int bus) {
    MoteusFrame f;
    f.arbitration_id = static_cast<uint32_t>(id) << 8;
    f.bus = bus;
    const auto put = [&](std::initializer_list<int> bytes) {
        for (int b : bytes) f.data[f.size++] = static_cast<uint8_t>(b);
    };
    const auto put_float = [&](float v) { std::memcpy(&f.data[f.size], &v, 4); f.size += 4; };
    put({0x21, 0x00, 10});  // mode = position
    put({0x2f, 0x01});      // position, velocity, torque
    put_float(0.125f);
    put_float(-0.5f);
    put_float(0.25f);
    put({0x23, 0x0d, 48, 31, 33});  // voltage (0.5 V), temperature, fault
    while (f.size < 32) put({0x50});  // padding as the pi3hat delivers it
    return f;
}
}  // namespace

TEST_CASE("position command reads back") {
    const MoteusFrame f = EncodeMoteusCommand(Position());
    CHECK(f.arbitration_id == 0x8002);
    CHECK(f.bus == 3);
    CHECK(f.reply_required);
    CHECK(f.expected_reply_size > 0);
    const auto w = Writes(f);
    CHECK(w.at(0x00) == 10);  // position mode
    CHECK(w.at(0x20) == Approx(0.25));
    CHECK(w.at(0x21) == Approx(-0.5));
    CHECK(w.at(0x25) == Approx(0.75));  // max torque
    CHECK(w.at(0x27) == Approx(0.1));   // watchdog
    CHECK(w.at(0x28) == Approx(1.0));   // velocity limit
    CHECK(w.at(0x29) == Approx(4.0));   // accel limit
}

TEST_CASE("velocity mode sends a NaN position") {
    MotorCommand c = Position();
    c.position = std::numeric_limits<double>::quiet_NaN();
    const auto w = Writes(EncodeMoteusCommand(c));
    CHECK(std::isnan(w.at(0x20)));
    CHECK(w.at(0x21) == Approx(-0.5));
}

TEST_CASE("stop command only stops") {
    MotorCommand c;
    c.id = 1;
    const auto w = Writes(EncodeMoteusCommand(c));
    REQUIRE(w.size() == 1);
    CHECK(w.at(0x00) == 0);
}

TEST_CASE("frames are what moteus::Controller would send") {
    moteus::Controller theirs = TheirController();
    MotorCommand c = Position();
    moteus::PositionMode::Command cmd;
    cmd.position = c.position;
    cmd.velocity = c.velocity;
    cmd.velocity_limit = c.velocity_limit;
    cmd.accel_limit = c.accel_limit;
    cmd.maximum_torque = c.max_torque;
    cmd.watchdog_timeout = c.watchdog_s;
    CheckSameFrame(EncodeMoteusCommand(c), theirs.MakePosition(cmd));
    cmd.position = c.position = std::numeric_limits<double>::quiet_NaN();
    CheckSameFrame(EncodeMoteusCommand(c), theirs.MakePosition(cmd));
    c.kind = MotorCommand::Kind::Stop;
    CheckSameFrame(EncodeMoteusCommand(c), theirs.MakeStop());
}

TEST_CASE("replies are decoded, and only from the right motor and bus") {
    const MotorCommand c = Position();
    MotorReply r;
    REQUIRE(DecodeMoteusReply(Reply(2, 3), c, &r));
    CHECK(r.id == 2);
    CHECK(r.mode == motor_mode::kPosition);
    CHECK(r.position == Approx(0.125));
    CHECK(r.velocity == Approx(-0.5));
    CHECK(r.torque == Approx(0.25));
    CHECK(r.voltage == Approx(24));
    CHECK(r.temperature == Approx(31));
    CHECK(r.fault == 33);

    CHECK_FALSE(DecodeMoteusReply(Reply(1, 3), c, &r));  // other motor
    CHECK_FALSE(DecodeMoteusReply(Reply(2, 1), c, &r));  // same id, other bus
    MoteusFrame other_host = Reply(2, 3);
    other_host.arbitration_id |= 5;
    CHECK_FALSE(DecodeMoteusReply(other_host, c, &r));
    CHECK_FALSE(DecodeMoteusReply(EncodeMoteusCommand(c), c, &r));  // our own frame
}

TEST_CASE("a truncated reply is an invalid position, not a crash") {
    MoteusFrame f = Reply(2, 3);
    MotorReply r;
    for (uint8_t size = 1; size < 20; ++size) {
        f.size = size;
        REQUIRE(DecodeMoteusReply(f, Position(), &r));
        if (size < 9) CHECK(std::isnan(r.position));
    }
}

TEST_CASE("impossible ids and buses are refused") {
    for (auto [id, bus] : {std::pair{0, 1}, {127, 1}, {-1, 1}, {1, 0}, {1, 6}}) {
        MotorCommand c;
        c.id = id;
        c.bus = bus;
        CHECK_THROWS_AS(EncodeMoteusCommand(c), std::runtime_error);
    }
}
