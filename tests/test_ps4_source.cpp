#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <fcntl.h>
#include <unistd.h>

#include <atomic>
#include <functional>

#include "turret/input/ps4_source.h"

using namespace turret;
using namespace std::chrono_literals;
using Catch::Approx;
using Button = Ps4Pad::Button;
using Type = MotionCommand::Type;

namespace {
input_event Ev(int type, int code, int value) {
    input_event e = {};
    e.type = static_cast<__u16>(type);
    e.code = static_cast<__u16>(code);
    e.value = value;
    return e;
}

bool Eventually(const std::function<bool()>& ok) {
    for (int i = 0; i < 1000; ++i) {
        if (ok()) return true;
        std::this_thread::sleep_for(2ms);
    }
    return false;
}

// A Ps4Source reading from a pipe that Plug() and Unplug() at will.
struct Rig {
    MotionCommandQueue queue;
    StateStore state;
    std::atomic<int> next_fd{-1}, toggles{0}, snapshots{0}, tracks{0}, dx{0}, dy{0};
    std::atomic<int> sensor_fd{-1};    // the read end, once
    int write_fd = -1;
    Ps4Source source{TeleopConfig{}, queue, state,
                     {[this] { ++toggles; }, [this](int x, int y) { dx += x; dy += y; },
                      [this] { ++snapshots; }, [this] { ++tracks; }}};

    Rig() {
        source.SetFinder([this](std::string* name) { *name = "fake"; return next_fd.exchange(-1); }, 20ms);
        source.SetSensorFinder([this](int) { return sensor_fd.exchange(-1); });
        source.Start();
    }
    ~Rig() { source.Stop(); Unplug(); if (next_fd >= 0) ::close(next_fd); }
    SourceInput Read() { return source.Read(Ps4Source::Clock::now()); }
    void Plug() {
        int fds[2];
        REQUIRE(::pipe2(fds, O_NONBLOCK | O_CLOEXEC) == 0);
        write_fd = fds[1];
        next_fd = fds[0];
        REQUIRE(Eventually([&] { return Read().connected && state.Get().ps4.connected; }));
    }
    void Unplug() { if (write_fd >= 0) ::close(write_fd); write_fd = -1; }
    void Send(int type, int code, int value) {
        const input_event e[] = {Ev(type, code, value), Ev(EV_SYN, SYN_REPORT, 0)};
        REQUIRE(::write(write_fd, e, sizeof(e)) == sizeof(e));
    }
    std::vector<Type> Commands(size_t n) {
        std::vector<Type> out;
        Eventually([&] {
            for (const auto& c : queue.Drain()) { CHECK(c.source == SourceId::Ps4); out.push_back(c.type); }
            return out.size() >= n;
        });
        return out;
    }
};
}  // namespace

TEST_CASE("only the gamepad node matches") {
    CHECK(IsPs4Gamepad("Wireless Controller", true, true, true));
    CHECK(IsPs4Gamepad("Sony Interactive Entertainment Wireless Controller", true, true, true));
    CHECK_FALSE(IsPs4Gamepad("Wireless Controller Touchpad", true, false, false));
    CHECK_FALSE(IsPs4Gamepad("Wireless Controller Motion Sensors", true, true, false));
    CHECK_FALSE(IsPs4Gamepad("Xbox Pad", true, true, true));
}

TEST_CASE("pad: sticks, signs and calibration") {
    Ps4Pad p;
    p.HandleEvent(Ev(EV_ABS, ABS_RX, 255));
    p.HandleEvent(Ev(EV_ABS, ABS_Y, 0));
    CHECK(p.yaw() == 1.0);    // right
    CHECK(p.pitch() == 1.0);  // stick up
    p.HandleEvent(Ev(EV_ABS, ABS_X, 0));   // unused axes
    p.HandleEvent(Ev(EV_ABS, ABS_RY, 0));
    CHECK(p.yaw() == 1.0);
    CHECK(p.pitch() == 1.0);
    p.SetCalibration({-100, 100}, {0, 0}, {}, {});
    p.HandleEvent(Ev(EV_ABS, ABS_Y, 50));
    p.HandleEvent(Ev(EV_ABS, ABS_RX, 7));  // nonsense range
    CHECK(p.pitch() == Approx(-0.5));
    CHECK(p.yaw() == 0.0);
}

TEST_CASE("pad: a press counts once") {
    Ps4Pad p;
    int presses = 0;
    p.OnPress([&](Button b) { CHECK(b == Button::Cross); ++presses; });
    p.HandleEvent(Ev(EV_KEY, BTN_SOUTH, 1));
    p.HandleEvent(Ev(EV_KEY, BTN_SOUTH, 2));  // autorepeat
    p.HandleEvent(Ev(EV_KEY, BTN_SOUTH, 1));
    p.HandleEvent(Ev(EV_KEY, BTN_SOUTH, 0));
    CHECK(presses == 1);
}

TEST_CASE("pad: dropped events are resolved by re-reading the state") {
    Ps4Pad p;
    std::vector<Button> pressed;
    p.OnPress([&](Button b) { pressed.push_back(b); });
    p.HandleEvent(Ev(EV_ABS, ABS_RX, 255));
    CHECK_FALSE(p.HandleEvent(Ev(EV_SYN, SYN_DROPPED, 0)));
    CHECK_FALSE(p.HandleEvent(Ev(EV_KEY, BTN_SOUTH, 1)));  // rest of a broken packet
    REQUIRE(p.HandleEvent(Ev(EV_SYN, SYN_REPORT, 0)));
    Ps4Pad::Snapshot s;
    s.cross = s.circle = s.l1 = true;
    p.Sync(s);
    CHECK(std::abs(p.yaw()) < 0.01);
    CHECK(p.down(Button::L1));
    CHECK(pressed == std::vector{Button::Circle});  // disarm is honoured, arm is not guessed
    p.HandleEvent(Ev(EV_ABS, ABS_RX, 0));           // normal service resumes
    CHECK(p.yaw() == -1.0);
}

TEST_CASE("pad: L2 is the trigger") {
    Ps4Pad p;
    const auto l2 = [&](int raw) { p.HandleEvent(Ev(EV_ABS, ABS_Z, raw)); return p.trigger(); };
    CHECK(l2(255) == 0);  // held from the start: not a press
    CHECK(l2(8) == 0);    // does not quite return to its end
    CHECK(l2(20) > 0);
    CHECK(l2(20) < 0.05);
    CHECK(l2(127) == Approx(0.5).margin(0.01));
    CHECK(l2(245) == 1);
    CHECK(l2(255) == 1);
    CHECK(p.yaw() == 0);

    // After dropped events the device's own state counts, with its own range.
    Ps4Pad::Snapshot s;
    p.HandleEvent(Ev(EV_SYN, SYN_DROPPED, 0));
    p.SetCalibration({}, {}, {0, 1023}, {});
    p.Sync(s);
    CHECK(p.trigger() == 0);
    CHECK(l2(255) == Approx(0.22).margin(0.01));
    s.l2 = 1023;
    p.Sync(s);
    CHECK(p.trigger() == 1);
    p.SetCalibration({}, {}, {0, 0}, {});
    CHECK(l2(255) == 0);  // nonsense range

    p.SetCalibration({}, {}, {}, {});
    CHECK(l2(255) == 1);
    p.Reset();
    CHECK(p.trigger() == 0);
    p.Sync(s);  // plugged in again, still held
    CHECK(p.trigger() == 0);
}

TEST_CASE("pad: R2 counts once per press, past half") {
    Ps4Pad p;
    int presses = 0;
    p.OnPress([&](Button b) { CHECK(b == Button::R2); ++presses; });
    for (int raw : {60, 120, 140, 125, 135, 120, 255, 130}) p.HandleEvent(Ev(EV_ABS, ABS_RZ, raw));
    CHECK(presses == 1);  // trembling around the middle
    p.HandleEvent(Ev(EV_KEY, BTN_TR2, 1));
    CHECK(presses == 1);
    p.HandleEvent(Ev(EV_ABS, ABS_RZ, 60));
    p.HandleEvent(Ev(EV_ABS, ABS_RZ, 200));
    CHECK(presses == 2);
    Ps4Pad::Snapshot s;
    p.Sync(s);
    s.r2 = 255;
    p.Sync(s);  // found pressed: not a new press
    CHECK(presses == 2);
}

TEST_CASE("source: L2 goes to 0 when stale or unplugged") {
    Rig r;
    r.Plug();
    r.Send(EV_ABS, ABS_Z, 255);
    REQUIRE(Eventually([&] { return r.Read().trigger == 1; }));
    CHECK_FALSE(r.Read().moving());
    std::this_thread::sleep_for(400ms);  // no events, yet still held
    CHECK(r.Read().trigger == 1);
    CHECK(r.source.Read(Ps4Source::Clock::now() + 1s).trigger == 0);  // reader stuck
    r.Unplug();
    CHECK(Eventually([&] { return !r.Read().connected; }));
    CHECK(r.Read().trigger == 0);
}

// The motion sensors, which report all the time while the link is up.
struct Sensors {
    int fd = -1;
    std::atomic<bool> up{true}, stop{false};
    std::thread thread;
    explicit Sensors(Rig& r) {
        int fds[2];
        REQUIRE(::pipe2(fds, O_NONBLOCK | O_CLOEXEC) == 0);
        fd = fds[1];
        r.sensor_fd = fds[0];
        thread = std::thread([this] {
            const input_event e = Ev(EV_MSC, MSC_TIMESTAMP, 1);
            while (!stop) {
                if (up && ::write(fd, &e, sizeof(e)) < 0) {}
                std::this_thread::sleep_for(5ms);
            }
        });
    }
    ~Sensors() { stop = true; thread.join(); }
};

TEST_CASE("source: a lost link counts as gone, long before Bluetooth says so") {
    Rig r;
    Sensors s(r);
    r.Plug();
    r.Send(EV_ABS, ABS_Z, 255);
    r.Send(EV_ABS, ABS_RX, 255);
    REQUIRE(Eventually([&] { return r.Read().trigger == 1 && r.Read().moving(); }));
    std::this_thread::sleep_for(1300ms);     // held perfectly still
    REQUIRE(r.Read().trigger == 1);
    REQUIRE(r.Read().moving());

    s.up = false;
    const auto t = Ps4Source::Clock::now();
    REQUIRE(Eventually([&] { return !r.Read().connected; }));
    CHECK(Ps4Source::Clock::now() - t < 600ms);
    CHECK(r.Read().trigger == 0);
    CHECK_FALSE(r.Read().moving());
    CHECK(Eventually([&] { return !r.state.Get().ps4.connected; }));

    // Pressed during the gap: only a disarm may come through afterwards.
    r.Send(EV_KEY, BTN_SOUTH, 1);
    r.Send(EV_KEY, BTN_EAST, 1);
    s.up = true;
    CHECK(Eventually([&] { return r.Read().connected && r.state.Get().ps4.connected; }));
    CHECK(r.Commands(1) == std::vector{Type::Disarm});
    std::this_thread::sleep_for(200ms);
    r.Send(EV_KEY, BTN_SOUTH, 0);
    r.Send(EV_KEY, BTN_SOUTH, 1);
    CHECK(r.Commands(1) == std::vector{Type::Arm});
}

TEST_CASE("source: without motion sensors, what is held still expires") {
    Rig r;
    r.Plug();
    r.Send(EV_ABS, ABS_Z, 255);
    REQUIRE(Eventually([&] { return r.Read().trigger == 1; }));
    std::this_thread::sleep_for(1200ms);
    CHECK(r.Read().trigger == 0);
    CHECK(r.Read().connected);
    r.Send(EV_KEY, BTN_SOUTH, 1);            // after a rest, buttons work at once
    CHECK(r.Commands(1) == std::vector{Type::Arm});
}

TEST_CASE("source: buttons and callbacks") {
    Rig r;
    CHECK(r.state.Get().ps4.enabled);
    CHECK_FALSE(r.Read().connected);
    r.Plug();
    CHECK(r.state.Get().ps4.device == "fake");
    for (int b : {BTN_SOUTH, BTN_NORTH, BTN_EAST, BTN_START, BTN_WEST, BTN_TR}) r.Send(EV_KEY, b, 1);
    CHECK(r.Commands(4) == std::vector{Type::Arm, Type::Home, Type::Disarm, Type::Disarm});
    r.Send(EV_ABS, ABS_HAT0X, 1);
    r.Send(EV_ABS, ABS_HAT0Y, -1);
    CHECK(Eventually([&] { return r.dy == -32; }));
    CHECK(r.dx == 32);
    CHECK(r.toggles == 1);
    CHECK(r.snapshots == 1);
    r.Send(EV_KEY, BTN_TR2, 1);  // a light touch
    r.Send(EV_KEY, BTN_TL2, 1);
    std::this_thread::sleep_for(30ms);
    CHECK(r.tracks == 0);
    CHECK(r.Read().trigger == 0);
    r.Send(EV_ABS, ABS_RZ, 200);
    CHECK(Eventually([&] { return r.tracks == 1; }));
    r.Send(EV_ABS, ABS_RZ, 255);
    r.Send(EV_ABS, ABS_RZ, 0);
    r.Send(EV_ABS, ABS_RZ, 255);
    CHECK(Eventually([&] { return r.tracks == 2; }));
    CHECK(r.queue.Drain().empty());
    CHECK_FALSE(r.Read().moving());
}

TEST_CASE("source: sticks, fine mode, unplug and replug") {
    Rig r;
    r.Plug();
    CHECK_FALSE(r.Read().moving());
    r.Send(EV_ABS, ABS_RX, 255);
    REQUIRE(Eventually([&] { return r.Read().moving(); }));
    CHECK(r.Read().yaw_vel == Approx(1.0));
    r.Send(EV_KEY, BTN_TL, 1);
    CHECK(Eventually([&] { return r.Read().yaw_vel == Approx(0.2); }));
    std::this_thread::sleep_for(400ms);  // no events, yet a held stick stays valid
    CHECK(r.Read().moving());
    CHECK_FALSE(r.source.Read(Ps4Source::Clock::now() + 1s).moving());  // reader stuck

    r.Unplug();
    REQUIRE(Eventually([&] { return !r.Read().connected; }));
    CHECK_FALSE(r.Read().moving());
    CHECK(Eventually([&] { return !r.state.Get().ps4.connected; }));

    r.Plug();
    CHECK_FALSE(r.Read().moving());
    r.Send(EV_ABS, ABS_RX, 255);
    CHECK(Eventually([&] { return r.Read().yaw_vel == Approx(1.0); }));  // L1 is forgotten
}

TEST_CASE("source: a disarm just before the unplug still counts") {
    Rig r;
    r.Plug();
    r.Send(EV_KEY, BTN_EAST, 1);
    r.Unplug();
    CHECK(r.Commands(1) == std::vector{Type::Disarm});
}

TEST_CASE("source: stops quickly with and without a controller") {
    const auto t = Ps4Source::Clock::now();
    { Rig r; }
    { Rig r; r.Plug(); }
    CHECK(Ps4Source::Clock::now() - t < 1s);
}
