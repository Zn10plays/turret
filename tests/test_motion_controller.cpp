#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <atomic>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <random>
#include <stdexcept>

#include "turret/core/config.h"
#include "turret/motion/motion_controller.h"
#include "turret/motion/sim_motor_bus.h"

using namespace turret;
using namespace std::chrono_literals;
using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
using Type = MotionCommand::Type;
using Clock = MotionController::Clock;

namespace {

// Motors that outlive the bus object, like the real ones, and a hat that can go
// missing or break.
struct Motors {
    explicit Motors(double dt) : sim(dt) {}
    SimMotorBus sim;
    std::atomic<bool> hat_present{true}, bus_broken{false};
    std::atomic<int> opened{0}, open_now{0};

    MotionController::BusFactory Factory() {
        return [this]() -> std::unique_ptr<MotorBus> {
            if (!hat_present) throw std::runtime_error("no pi3hat detected");
            return std::make_unique<Bus>(*this);
        };
    }

private:
    struct Bus : MotorBus {
        explicit Bus(Motors& motors) : m(motors) { ++m.opened; ++m.open_now; }
        ~Bus() override { --m.open_now; }
        void Cycle(const std::vector<MotorCommand>& c, std::vector<MotorReply>* r) override {
            if (m.bus_broken) throw std::runtime_error("bus broke");
            m.sim.Cycle(c, r);
        }
        Motors& m;
    };
};

struct FakeSource : ControlSource {
    explicit FakeSource(SourceId id) : id_(id) {}
    SourceId id() const override { return id_; }
    SourceInput Read(Clock::time_point) override {
        SourceInput in;
        in.connected = connected;
        in.kind = kind;
        in.yaw = aim_yaw;
        in.pitch = aim_pitch;
        in.yaw_vel = yaw;
        in.pitch_vel = pitch;
        in.trigger = trigger;
        return in;
    }
    void Overridden() override { ++overridden; }
    void Aim(double at_yaw, double at_pitch, double v = 0) {
        kind = SourceInput::Kind::Aim;
        aim_yaw = at_yaw;
        aim_pitch = at_pitch;
        yaw = v;
    }
    void Rest() { kind = SourceInput::Kind::Velocity; yaw = pitch = 0; }
    SourceId id_;
    // Not for tests with a real thread.
    SourceInput::Kind kind = SourceInput::Kind::Velocity;
    double aim_yaw = 0, aim_pitch = 0;
    int overridden = 0;
    std::atomic<double> trigger{0};
    std::atomic<bool> connected{true};
    std::atomic<double> yaw{0}, pitch{0};
};

// Remembers what it was told, and how often.
struct FakeTrigger : TriggerOutput {
    void Set(double v) override { value = v; ++calls; }
    TriggerStatus status() const override {
        TriggerStatus s;
        s.driver = "sim";
        s.available = true;
        s.value = value;
        s.duty = value > 0 ? 0.4 : 0;
        return s;
    }
    std::atomic<double> value{0.99};   // so that nobody forgets to switch it off
    std::atomic<int> calls{0};
};

struct Parts {
    explicit Parts(double dt) : motors(dt) {}
    MotionConfig cfg = [] { auto c = ParseConfig("").motion; c.driver = "sim"; c.check_position = false; return c; }();
    Motors motors;
    StateStore store;
    MotionCommandQueue queue;
    FakeSource ps4{SourceId::Ps4}, web{SourceId::Web}, tracker{SourceId::Tracker};
    FakeTrigger trigger;
    PoseHistory poses;

    MotionStatus Status() { return store.Get().motion; }
    void Send(Type t, SourceId s = SourceId::Web, double yaw = 0, double pitch = 0) {
        MotionCommand c;
        c.type = t;
        c.source = s;
        c.yaw_rev = yaw;
        c.pitch_rev = pitch;
        queue.Push(c);
    }
};

// Driven by hand with a made-up clock: exact and quick.
struct Rig : Parts {
    Rig() : Parts(1.0 / 200) {}
    MotionController mc{cfg, motors.Factory(), store, queue, {&ps4, &web, &tracker}, {&trigger, &poses}};
    Clock::time_point t{1000s};

    void Step() { mc.Step(t); t += 5ms; }
    void Run(double seconds) { for (int i = 0; i < seconds * 200; ++i) Step(); }
    MotionState State() { return Status().state; }
    void Arm(SourceId s = SourceId::Web) {
        Step();
        Send(Type::Arm, s);
        Step();
        REQUIRE(State() == MotionState::Armed);
    }
    double YawPos() { return motors.sim.Get(2).position; }
    bool Stopped() {
        return motors.sim.LastCommand(1).kind == MotorCommand::Kind::Stop &&
               motors.sim.LastCommand(2).kind == MotorCommand::Kind::Stop;
    }
};

// The real thread and clock.
struct Live : Parts {
    Live() : Parts(0) { cfg.retry_s = 0.1; }
    bool Eventually(const std::function<bool(const MotionStatus&)>& ok) {
        for (int i = 0; i < 600; ++i) {
            if (ok(Status())) return true;
            std::this_thread::sleep_for(5ms);
        }
        return false;
    }
    bool Reaches(MotionState s) {
        return Eventually([s](const MotionStatus& m) { return m.state == s; });
    }
};

}  // namespace

TEST_CASE("starts Safe; nothing moves without Arm") {
    Rig r;
    CHECK(r.State() == MotionState::Unavailable);
    r.Step();
    CHECK(r.State() == MotionState::Safe);
    CHECK(r.Status().fault.empty());
    CHECK(r.Status().simulated);
    r.ps4.yaw = 1;
    r.web.pitch = 1;
    for (int i = 0; i < 400; ++i) {
        r.Send(i % 2 ? Type::Home : Type::Goto, SourceId::Web, 0.3, 0.3);
        r.Step();
        REQUIRE(r.Stopped());
    }
    CHECK(r.YawPos() == 0);
    CHECK(r.State() == MotionState::Safe);
}

TEST_CASE("arm, jog, release, disarm") {
    Rig r;
    r.Arm();
    CHECK(r.Status().active_source == SourceId::Web);
    r.web.yaw = 0.3;
    r.Run(0.5);
    CHECK(r.YawPos() > 0.05);
    r.web.yaw = 0;
    r.Run(0.5);
    CHECK(r.Status().yaw.control == "hold");
    r.Send(Type::Disarm, SourceId::Tracker);  // anyone, registered or not
    r.Step();
    CHECK(r.State() == MotionState::Safe);
    CHECK(r.Stopped());
    CHECK(r.Status().active_source == SourceId::None);
}

TEST_CASE("goto goes there, and a jog against the limit still cancels it") {
    Rig r;
    r.Arm();
    r.Send(Type::Goto, SourceId::Web, 9, 0.1);
    r.Run(4);
    CHECK(r.YawPos() == Approx(0.5).margin(0.005));
    CHECK(r.motors.sim.Get(1).position == Approx(0.1).margin(0.005));
    r.Send(Type::Home);
    r.Step();
    r.web.yaw = 0.5;  // outward, where the soft limit allows nothing
    r.Run(1);
    CHECK(r.YawPos() > 0.45);
    CHECK(r.State() == MotionState::Armed);
}

TEST_CASE("active source lost during a Goto: brake, hold, disarm later") {
    Rig r;
    r.Arm();
    r.Send(Type::Goto, SourceId::Web, 0.45, 0);
    r.Run(0.3);
    r.web.connected = false;
    r.Run(0.5);
    const double held = r.YawPos();
    CHECK(held < 0.35);
    CHECK(r.Status().yaw.control == "hold");
    CHECK(r.Status().active_source == SourceId::None);
    r.web.connected = true;  // coming back does not resume it
    r.Run(4);
    CHECK(r.State() == MotionState::Armed);
    CHECK(r.YawPos() == Approx(held).margin(0.003));
    r.Run(0.6);
    CHECK(r.State() == MotionState::Safe);
    CHECK(r.Stopped());
}

TEST_CASE("trip goes to Fault, then Arm re-arms or Disarm clears") {
    Rig r;
    r.Arm();
    r.motors.sim.InjectFault(1, 33);
    r.Step();
    CHECK(r.State() == MotionState::Fault);
    CHECK_THAT(r.Status().fault, ContainsSubstring("pitch") && ContainsSubstring("33"));
    CHECK(r.Stopped());
    r.Run(1);
    CHECK(r.State() == MotionState::Fault);
    SECTION("arm") {
        r.Send(Type::Arm);
        r.Step();
        CHECK(r.State() == MotionState::Armed);
    }
    SECTION("disarm") {
        r.Send(Type::Disarm);
        r.Step();
        CHECK(r.State() == MotionState::Safe);
    }
    CHECK(r.Status().fault.empty());
}

TEST_CASE("a refused arm says why and is not remembered") {
    Rig r;
    r.motors.sim.SetPosition(2, 0.8);
    r.Step();
    r.Send(Type::Arm);
    r.Step();
    CHECK(r.State() == MotionState::Safe);
    CHECK_THAT(r.Status().fault, ContainsSubstring("yaw outside travel limits"));
    r.motors.sim.SetPosition(2, 0);
    r.Run(1);
    CHECK(r.State() == MotionState::Safe);
    r.web.connected = false;
    r.Send(Type::Arm);
    r.Step();
    CHECK_THAT(r.Status().fault, ContainsSubstring("web is not connected"));
    r.Send(Type::Disarm);
    r.Step();
    CHECK(r.Status().fault.empty());
}

TEST_CASE("no hat at start: keeps retrying, drops commands, never arms") {
    Rig r;
    r.motors.hat_present = false;
    r.Step();
    CHECK(r.State() == MotionState::Unavailable);
    CHECK_THAT(r.Status().fault, ContainsSubstring("no pi3hat"));
    r.Send(Type::Arm);
    r.Run(1);
    r.motors.hat_present = true;
    r.Send(Type::Arm);  // in the queue when the bus comes up
    r.Run(1.1);
    CHECK(r.motors.opened == 1);
    CHECK(r.State() == MotionState::Safe);
    r.Run(0.5);
    CHECK(r.State() == MotionState::Safe);
}

TEST_CASE("arm sent while the bus is opening is dropped") {
    Rig r;
    bool sent = false;
    MotionController mc(r.cfg, [&]() -> std::unique_ptr<MotorBus> {
        r.Send(Type::Arm);
        sent = true;
        return r.motors.Factory()();
    }, r.store, r.queue, {&r.ps4, &r.web});
    mc.Step(r.t);
    mc.Step(r.t + 5ms);
    CHECK(sent);
    CHECK(r.State() == MotionState::Safe);
}

TEST_CASE("bus failure while moving, then recovery") {
    Rig r;
    r.Arm();
    r.web.yaw = 0.2;
    r.Run(3 * 0.1);
    r.motors.bus_broken = true;
    r.Step();
    CHECK(r.State() == MotionState::Unavailable);
    CHECK_THAT(r.Status().fault, ContainsSubstring("bus broke"));
    CHECK(r.motors.open_now == 0);
    const int before = r.motors.opened;
    r.Run(10);  // fails straight after every open: no faster than retry_s
    CHECK(r.motors.opened - before <= 6);
    r.motors.bus_broken = false;
    r.Run(2.1);
    CHECK(r.State() == MotionState::Safe);  // web still holds the stick
    CHECK_THAT(r.Status().fault, ContainsSubstring("bus broke"));
    CHECK(r.Stopped());
}

TEST_CASE("motor power switched off and on") {
    Rig r;
    const bool armed = GENERATE(false, true);
    if (armed) r.Arm();
    r.Run(0.5);
    r.motors.sim.SetSilent(2, true);
    r.Run(0.05);
    CHECK(r.State() == (armed ? MotionState::Armed : MotionState::Safe));  // a short gap is fine
    r.Run(0.1);
    CHECK(r.State() == MotionState::Unavailable);
    r.Run(2);
    CHECK_THAT(r.Status().fault, ContainsSubstring("yaw motor (id 2) not responding on CAN bus 1"));
    CHECK_FALSE(r.Status().yaw.online);
    CHECK(r.Status().pitch.online);
    r.motors.sim.SetSilent(2, false);
    r.Run(2.1);
    CHECK(r.State() == MotionState::Safe);
}

TEST_CASE("lost replies near a limit still brake in time") {
    // Commands arrive, replies do not: the axis moves on while the last known
    // position stays the same.
    struct Deaf : MotorBus {
        std::vector<MotorCommand> last;
        bool deaf = false;
        void Cycle(const std::vector<MotorCommand>& c, std::vector<MotorReply>* out) override {
            last = c;
            out->clear();
            if (deaf) return;
            for (const auto& cmd : c) { MotorReply m; m.id = cmd.id; m.position = 0.3; out->push_back(m); }
        }
    } bus;
    Gimbal g(ParseConfig("").motion.gimbal, bus);
    REQUIRE(g.Initialize());
    g.Arm();
    g.SetVelocity(1, 0);
    g.Update();
    const double seeing = bus.last[0].velocity;
    bus.deaf = true;
    for (int i = 0; i < 20; ++i) g.Update();
    CHECK(g.armed());
    CHECK(bus.last[0].velocity < seeing);
    g.Update();
    CHECK_FALSE(g.armed());
}

TEST_CASE("a source that throws does not take the controller down") {
    struct Bad : FakeSource {
        using FakeSource::FakeSource;
        bool bad = false;
        SourceInput Read(Clock::time_point t) override {
            if (bad) throw std::runtime_error("source broke");
            return FakeSource::Read(t);
        }
    };
    Rig r;
    Bad web(SourceId::Web);
    MotionController mc(r.cfg, r.motors.Factory(), r.store, r.queue, {&web});
    mc.Step(r.t);
    r.Send(Type::Arm);
    mc.Step(r.t + 5ms);
    REQUIRE(r.State() == MotionState::Armed);
    web.bad = true;
    mc.Step(r.t + 10ms);
    CHECK(r.State() == MotionState::Unavailable);
    CHECK(r.Stopped());
}

TEST_CASE("loans") {
    Rig r;
    std::string why;
    SECTION("refused while armed, and nothing changes") {
        r.Arm();
        CHECK_FALSE(r.mc.Release("test", &why));
        CHECK_THAT(why, ContainsSubstring("armed"));
        r.Step();
        CHECK(r.State() == MotionState::Armed);
        CHECK(r.motors.open_now == 1);
    }
    SECTION("lent and returned") {
        r.Step();
        REQUIRE(r.mc.Release("test", &why));
        CHECK(r.motors.open_now == 0);
        CHECK(r.Stopped());
        CHECK(r.State() == MotionState::OnLoan);
        CHECK(r.Status().loaned_to == "test");
        CHECK_FALSE(r.mc.Release("other", &why));
        CHECK_THAT(why, ContainsSubstring("test"));
        r.Send(Type::Arm);
        r.Run(5);  // longer than retry_s: must not reopen
        CHECK(r.motors.opened == 1);
        CHECK(r.State() == MotionState::OnLoan);
        r.mc.Reclaim();
        CHECK(r.State() == MotionState::Safe);
        CHECK(r.Status().loaned_to.empty());
        r.Run(0.1);
        CHECK(r.State() == MotionState::Safe);
        r.mc.Reclaim();  // not on loan: nothing to do
        CHECK(r.motors.opened == 2);
    }
    SECTION("possible without motors; a failed reopen is retried") {
        r.motors.hat_present = false;
        r.Step();
        REQUIRE(r.mc.Release("test", &why));
        r.mc.Reclaim();
        CHECK(r.State() == MotionState::Unavailable);
        r.motors.hat_present = true;
        r.Run(2.1);
        CHECK(r.State() == MotionState::Safe);
    }
}

// ---------------------------------------------------------------------
// Is the position still right?
// ---------------------------------------------------------------------

namespace {
// Rigs in here are "runs of the program" that share motors and a state folder.
struct Checked {
    Checked() {
        std::string t = (std::filesystem::temp_directory_path() / "turret-position-XXXXXX").string();
        REQUIRE(mkdtemp(t.data()));
        dir = t;
        parts.cfg.check_position = true;
        parts.cfg.position_file = dir + "/position";
        Start();
    }
    ~Checked() { mc.reset(); std::filesystem::remove_all(dir); }
    void Start() {
        mc = std::make_unique<MotionController>(parts.cfg, parts.motors.Factory(), parts.store, parts.queue,
                                                std::vector<ControlSource*>{&parts.ps4, &parts.web});
    }
    void Run(double seconds) { for (int i = 0; i < seconds * 200; ++i) { mc->Step(t); t += 5ms; } }
    void Restart() { mc.reset(); Start(); Run(0.1); }
    bool Arm() {
        parts.Send(Type::Arm);
        Run(0.01);
        return parts.Status().state == MotionState::Armed;
    }
    void Confirm() {
        const auto s = parts.Status();
        parts.Send(Type::ConfirmPosition, SourceId::Web, s.yaw.position, s.pitch.position);
        Run(0.01);
    }
    std::string Why() { return parts.Status().confirm_position; }

    std::string dir;
    Parts parts{1.0 / 200};
    std::unique_ptr<MotionController> mc;
    Clock::time_point t{1000s};
};
}  // namespace

TEST_CASE("the very first arm needs the position confirmed") {
    Checked c;
    c.Run(0.1);
    CHECK_FALSE(c.Why().empty());
    CHECK_FALSE(c.Arm());
    CHECK_THAT(c.parts.Status().fault, ContainsSubstring("confirm"));
    c.parts.Send(Type::ConfirmPosition, SourceId::Web, 0.3, 0);  // not what it reads
    c.Run(0.01);
    CHECK_FALSE(c.Why().empty());
    CHECK_FALSE(c.Arm());
    c.Confirm();
    CHECK(c.Why().empty());
    CHECK(c.Arm());
}

TEST_CASE("position check across restarts of the program") {
    Checked c;
    c.Run(0.1);
    c.Confirm();
    REQUIRE(c.Arm());
    c.parts.Send(Type::Goto, SourceId::Web, 0.3, 0.1);
    c.Run(3);

    SECTION("clean restart: nothing to confirm") {
        c.parts.Send(Type::Disarm);
        c.Run(0.1);
        c.Restart();
        CHECK(c.Why().empty());
        CHECK(c.Arm());
    }
    SECTION("motors lost power too, and yaw comes back a step off") {
        c.parts.Send(Type::Disarm);
        c.Run(0.1);
        c.mc.reset();
        c.parts.motors.sim.Restart(2, 0.125);
        c.Start();
        c.Run(0.1);
        CHECK_THAT(c.Why(), ContainsSubstring("Yaw was at 108.0"));
        CHECK_FALSE(c.Arm());
        c.Restart();  // restarting the program is not a way around it
        CHECK_FALSE(c.Arm());
        c.Confirm();
        CHECK(c.Arm());
    }
    SECTION("no clean end while armed: unknown") {
        CHECK_FALSE(std::filesystem::exists(c.dir + "/position"));
        c.parts.motors.bus_broken = true;  // so that the end cannot be recorded
        c.mc.reset();
        c.parts.motors.bus_broken = false;
        c.Start();
        c.Run(0.1);
        CHECK_FALSE(c.Why().empty());
    }
    SECTION("damaged file: unknown") {
        c.parts.Send(Type::Disarm);
        c.Run(0.1);
        c.mc.reset();
        std::ofstream(c.dir + "/position") << "0.3 0.";
        c.Start();
        c.Run(0.1);
        CHECK_FALSE(c.Why().empty());
    }
}

TEST_CASE("the saved position goes as soon as an axis is turned by hand") {
    Checked c;
    c.Run(0.1);
    c.Confirm();
    const auto becomes = [&](bool there) {   // written by another thread, to a disk that may be busy
        for (int i = 0; i < 500 && std::filesystem::exists(c.dir + "/position") != there; ++i) {
            std::this_thread::sleep_for(20ms);
        }
        return std::filesystem::exists(c.dir + "/position") == there;
    };
    c.Run(1.2);
    CHECK(becomes(true));
    c.parts.motors.sim.SetPosition(2, 0.03);
    c.Run(0.01);
    CHECK(becomes(false));
    CHECK(c.Why().empty());
    c.Run(1.2);
    CHECK(becomes(true));
}

TEST_CASE("motor power cycle while the program runs") {
    Checked c;
    c.Run(0.1);
    c.Confirm();
    c.parts.motors.sim.SetPosition(2, 0.05);
    c.Run(0.1);
    double at = 0.05;
    SECTION("long, same reading afterwards") {
        c.parts.motors.sim.SetSilent(2, true);
        c.Run(1);
        c.parts.motors.sim.SetSilent(2, false);
        c.Run(2.1);
        CHECK(c.Why().empty());
        CHECK(c.Arm());
        return;
    }
    // From 0.05 to 0.3 by hand, in steps a hand could make.
    for (; at < 0.3; at += 0.01) { c.parts.motors.sim.SetPosition(2, at); c.Run(0.01); }
    REQUIRE(c.Why().empty());
    SECTION("long, yaw off by two steps") {
        c.parts.motors.sim.SetSilent(2, true);
        c.Run(1);
        c.parts.motors.sim.Restart(2, 0.125);
        c.parts.motors.sim.SetSilent(2, false);
        c.Run(2.1);
        CHECK_FALSE(c.Why().empty());
        CHECK_FALSE(c.Arm());
    }
    SECTION("too short to be missed on the bus") {
        c.parts.motors.sim.Restart(2, 0.125);
        c.Run(0.01);
        CHECK_THAT(c.Why(), ContainsSubstring("yaw position jumped"));
        CHECK_FALSE(c.Arm());
    }
    SECTION("while armed") {
        REQUIRE(c.Arm());
        c.Run(0.5);
        c.parts.motors.sim.Restart(2, 0.125);
        c.Run(0.01);
        CHECK(c.parts.Status().state == MotionState::Fault);
        CHECK_FALSE(c.Arm());
        c.Confirm();
        CHECK(c.Arm());
    }
}

TEST_CASE("pitch near zero at power-up needs no confirmation, yaw does") {
    Checked c;
    c.Run(0.1);
    CHECK_THAT(c.Why(), ContainsSubstring("Yaw") && !ContainsSubstring("Pitch"));
    c.Confirm();
    REQUIRE(c.Arm());
    c.parts.Send(Type::Goto, SourceId::Web, 0, 0.22);
    c.Run(3);
    c.parts.Send(Type::Disarm);
    c.Run(0.1);

    SECTION("a restart of the program alone keeps a pitch far from zero") {
        c.Restart();
        CHECK(c.Why().empty());
        CHECK(c.Arm());
    }
    SECTION("switched off, and level again when switched on") {
        c.mc.reset();
        c.parts.motors.sim.SetPosition(1, -0.045);
        c.Start();
        c.Run(0.1);
        CHECK(c.Why().empty());
        CHECK(c.Arm());
    }
    SECTION("the saved position is lost") {
        c.mc.reset();
        std::filesystem::remove(c.dir + "/position");
        SECTION("pitch level") {
            c.parts.motors.sim.SetPosition(1, 0.03);
            c.Start();
            c.Run(0.1);
            CHECK_THAT(c.Why(), ContainsSubstring("Yaw") && !ContainsSubstring("Pitch"));
        }
        SECTION("pitch more than half a step off") {
            c.parts.motors.sim.SetPosition(1, 0.055);
            c.Start();
            c.Run(0.1);
            CHECK_THAT(c.Why(), ContainsSubstring("Yaw") && ContainsSubstring("Pitch"));
        }
    }
    SECTION("pitch reads something else, but not near zero") {
        c.mc.reset();
        c.parts.motors.sim.SetPosition(1, 0.12);
        c.Start();
        c.Run(0.1);
        CHECK_THAT(c.Why(), ContainsSubstring("Pitch was at") && !ContainsSubstring("Yaw"));
        CHECK_FALSE(c.Arm());
    }
    SECTION("motor power fails while the program runs, with pitch up") {
        for (double at = 0.22; at > 0.1; at -= 0.01) { c.parts.motors.sim.SetPosition(1, at); c.Run(0.01); }
        c.parts.motors.sim.SetPosition(1, 0.1);
        c.Run(0.1);
        c.parts.motors.sim.SetSilent(1, true);
        c.Run(1);
        c.parts.motors.sim.Restart(1, 0.1);  // reads 0, but points up by 36 degrees
        c.parts.motors.sim.SetSilent(1, false);
        c.Run(2.1);
        CHECK_THAT(c.Why(), ContainsSubstring("Pitch was at") && !ContainsSubstring("Yaw"));
        CHECK_FALSE(c.Arm());
    }
}

TEST_CASE("a pitch controller that restarts in operation needs a confirmation") {
    Checked c;
    c.Run(0.1);
    c.Confirm();
    REQUIRE(c.Arm());
    c.parts.Send(Type::Goto, SourceId::Web, 0, 0.1);
    c.Run(3);
    const bool armed = GENERATE(false, true);
    if (!armed) { c.parts.Send(Type::Disarm); c.Run(0.1); }
    c.parts.motors.sim.Restart(1, 0.1);
    c.Run(0.01);
    CHECK_THAT(c.Why(), ContainsSubstring("pitch position jumped") && !ContainsSubstring("aw"));
    CHECK_FALSE(c.Arm());
    // It reads near zero now, but that must not settle it.
    c.Restart();
    CHECK_THAT(c.Why(), ContainsSubstring("Pitch"));
    CHECK_FALSE(c.Arm());
    c.Restart();
    CHECK_FALSE(c.Arm());
    c.Confirm();
    CHECK(c.Arm());
    c.parts.Send(Type::Disarm);
    c.Run(1.5);
    c.Restart();
    CHECK(c.Why().empty());
}

// ---------------------------------------------------------------------
// Mouse and tracker
// ---------------------------------------------------------------------

TEST_CASE("mouse: nudges move the aim point, the stick takes over") {
    Rig r;
    r.Arm();
    r.web.kind = SourceInput::Kind::Nudge;
    r.web.aim_yaw = 0.0005;
    r.Run(0.5);  // 100 of them: 0.1 rev/s
    r.web.aim_yaw = 0;
    CHECK(r.Status().yaw.control == "aim");
    r.Run(0.5);
    CHECK(r.YawPos() == Approx(0.05).margin(0.002));
    CHECK(r.Status().yaw.control == "hold");
    r.web.aim_yaw = 0.0005;
    r.Run(0.1);
    r.ps4.yaw = -0.2;
    r.Run(0.3);
    CHECK(r.Status().active_source == SourceId::Ps4);
    CHECK(r.Status().yaw.control == "vel");
    CHECK(r.YawPos() < 0.05);
}

TEST_CASE("tracker: steers until a person moves, then is told and stays out") {
    Rig r;
    r.Arm();
    for (int i = 0; i < 400; ++i) { r.tracker.Aim(0.1 + i * 0.0005, 0.05, 0.1); r.Step(); }
    CHECK(r.Status().active_source == SourceId::Tracker);
    CHECK(r.Status().yaw.control == "aim");
    CHECK(r.YawPos() == Approx(0.2995).margin(0.002));
    CHECK(r.tracker.overridden == 0);
    r.ps4.yaw = -0.3;
    r.Run(0.2);
    r.ps4.yaw = 0;
    r.Run(2);
    CHECK(r.tracker.overridden == 1);
    CHECK(r.Status().active_source == SourceId::Ps4);
    CHECK(r.YawPos() < 0.29);
    CHECK(r.State() == MotionState::Armed);
}

TEST_CASE("tracker: its target ends, or its person leaves") {
    Rig r;
    r.ps4.connected = false;
    r.Arm();
    for (int i = 0; i < 200; ++i) { r.tracker.Aim(i * 0.001, 0, 0.2); r.Step(); }
    const double at = r.YawPos();
    SECTION("ends: brakes and stays armed") {
        r.tracker.Rest();
        r.Run(8);
        CHECK(r.State() == MotionState::Armed);
        CHECK(r.tracker.overridden == 0);
    }
    SECTION("nobody left: brakes and disarms") {
        r.web.connected = false;
        r.Run(1);
        CHECK(r.State() == MotionState::Armed);
        CHECK(r.Status().active_source == SourceId::None);
        CHECK(r.tracker.overridden == 1);
        r.Run(4.1);
        CHECK(r.State() == MotionState::Safe);
    }
    CHECK(r.YawPos() - at < 0.01);
}

TEST_CASE("tracker: told once when a trip, a disarm or a dead bus ends it") {
    Rig r;
    r.Arm();
    r.tracker.Aim(0.2, 0);
    r.Run(0.2);
    REQUIRE(r.Status().active_source == SourceId::Tracker);
    SECTION("trip") { r.motors.sim.InjectFault(1, 33); }
    SECTION("disarm") { r.Send(Type::Disarm); }
    SECTION("bus") { r.motors.bus_broken = true; }
    r.Run(0.1);
    CHECK(r.tracker.overridden == 1);
    r.motors.bus_broken = false;
    r.Run(2.1);
    r.Send(Type::Arm);
    r.Run(1);
    CHECK(r.State() == MotionState::Armed);
    CHECK(r.tracker.overridden == 1);
    CHECK(r.Status().yaw.control == "hold");
}

// ---------------------------------------------------------------------
// Trigger
// ---------------------------------------------------------------------

TEST_CASE("trigger: only while armed, also while the tracker steers") {
    Rig r;
    r.web.trigger = 1;
    r.Run(0.1);
    CHECK(r.trigger.value == 0);
    r.Arm();  // still held
    r.Run(0.1);
    CHECK(r.trigger.value == 0);
    r.web.trigger = 0;
    r.tracker.Aim(0.2, 0);
    r.tracker.trigger = 1;
    r.Run(0.1);
    CHECK(r.trigger.value == 0);
    r.web.trigger = 0.7;
    r.Step();
    CHECK(r.trigger.value == 0.7);
    CHECK(r.Status().trigger.value == 0.7);  // published at once
    CHECK(r.Status().trigger.source == SourceId::Web);
    CHECK(r.Status().trigger.driver == "sim");
    CHECK(r.Status().active_source == SourceId::Tracker);

    bool still_armed = false;
    SECTION("released") { r.web.trigger = 0; still_armed = true; }
    SECTION("source lost") { r.web.connected = false; still_armed = true; }
    SECTION("disarmed") { r.Send(Type::Disarm); }
    SECTION("tripped") { r.motors.sim.InjectFault(1, 33); }
    SECTION("bus broken") { r.motors.bus_broken = true; }
    r.Step();
    CHECK(r.trigger.value == 0);
    CHECK(r.Status().trigger.value == 0);
    CHECK(r.Status().trigger.source == SourceId::None);
    CHECK((r.State() == MotionState::Armed) == still_armed);
}

TEST_CASE("trigger: set in every cycle, whatever the state") {
    Rig r;
    const auto every_cycle = [&] {
        const int before = r.trigger.calls;
        for (int i = 0; i < 20; ++i) {
            const int calls = r.trigger.calls;
            r.Step();
            REQUIRE(r.trigger.calls > calls);
            REQUIRE(r.trigger.value == 0);
        }
        return r.trigger.calls - before;
    };
    r.web.trigger = 1;
    r.motors.hat_present = false;
    every_cycle();
    REQUIRE(r.State() == MotionState::Unavailable);
    r.motors.hat_present = true;
    r.Run(2.1);
    every_cycle();
    REQUIRE(r.mc.Release("test", nullptr));
    every_cycle();
    REQUIRE(r.State() == MotionState::OnLoan);
}

TEST_CASE("trigger: off at the end and when a source breaks") {
    struct Bad : FakeSource {
        using FakeSource::FakeSource;
        bool bad = false;
        SourceInput Read(Clock::time_point t) override {
            if (bad) throw std::runtime_error("source broke");
            return FakeSource::Read(t);
        }
    } web(SourceId::Web);
    Rig r;
    MotionController mc(r.cfg, r.motors.Factory(), r.store, r.queue, {&web}, {&r.trigger, nullptr});
    mc.Step(r.t);
    r.Send(Type::Arm);
    for (int i = 1; i < 5; ++i) mc.Step(r.t + i * 5ms);
    web.trigger = 1;
    mc.Step(r.t + 25ms);
    REQUIRE(r.trigger.value == 1);
    SECTION("Stop") { mc.Stop(); }
    SECTION("exception") { web.bad = true; mc.Step(r.t + 30ms); }
    CHECK(r.trigger.value == 0);
    CHECK(r.Status().trigger.value == 0);
    CHECK(r.Status().trigger.source == SourceId::None);
}

TEST_CASE("without outputs everything else works") {
    Rig r;
    MotionController mc(r.cfg, r.motors.Factory(), r.store, r.queue, {&r.web});
    mc.Step(r.t);
    r.Send(Type::Arm);
    for (int i = 1; i < 5; ++i) mc.Step(r.t + i * 5ms);
    r.web.trigger = 1;
    mc.Step(r.t + 25ms);
    CHECK(r.State() == MotionState::Armed);
}

// ---------------------------------------------------------------------
// Pose history
// ---------------------------------------------------------------------

TEST_CASE("poses: one per cycle at the time it was measured, gone with the bus") {
    Rig r;
    r.Step();
    CHECK(r.poses.Get(r.t - 5ms + 3ms).has_value());  // readings while disarmed count too
    r.Arm();
    r.web.yaw = 0.4;
    r.web.pitch = -0.2;
    r.Run(0.3);
    const auto last = r.t - 5ms;
    const auto p = r.poses.Get(last + 1ms);
    REQUIRE(p);
    CHECK(p->yaw == Approx(r.YawPos()).margin(0.001));
    CHECK(p->yaw_vel == Approx(0.4).margin(0.001));
    CHECK(p->pitch_vel == Approx(-0.2).margin(0.001));
    // Half a cycle ago it was half a cycle's way back.
    CHECK(r.poses.Get(last - 47ms)->yaw == Approx(r.YawPos() - 0.4 * 0.047).margin(0.001));

    SECTION("a silent motor leaves a gap") {
        r.motors.sim.SetSilent(1, true);
        r.Run(0.05);
        CHECK_FALSE(r.poses.Get(r.t).has_value());
    }
    SECTION("bus closed") {
        r.motors.bus_broken = true;
        r.Step();
        CHECK_FALSE(r.poses.Get(last).has_value());
    }
    SECTION("controller restarted: older readings mean something else") {
        r.motors.sim.Restart(2, 0.05);
        r.Step();
        CHECK_FALSE(r.poses.Get(last).has_value());
    }
}

TEST_CASE("limits hold under random input from several sources") {
    const unsigned seed = GENERATE(1u, 2u, 3u, 4u);
    Rig r;
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> uniform(-1, 1);
    const auto chance = [&](double p) { return (uniform(rng) + 1) / 2 < p; };
    int armed_cycles = 0, aiming = 0, firing = 0;
    double furthest = 0;
    r.Step();
    for (int i = 0; i < 200 * 60; ++i) {
        for (FakeSource* s : {&r.ps4, &r.web, &r.tracker}) {
            if (chance(0.01)) {
                s->kind = static_cast<SourceInput::Kind>(rng() % 3);
                s->aim_yaw = uniform(rng);
                s->aim_pitch = uniform(rng);
            }
            if (chance(0.01)) s->trigger = chance(0.5) ? 0 : uniform(rng) * 2;
            if (s->kind == SourceInput::Kind::Aim) {   // the target moves as it says
                s->aim_yaw += s->yaw / 200;
                s->aim_pitch += s->pitch / 200;
            }
            if (chance(0.01)) { s->yaw = uniform(rng) * 20; s->pitch = uniform(rng) * 20; }
            if (chance(0.01)) { s->yaw = 0; s->pitch = 0; }
            if (chance(0.0005)) (chance(0.5) ? s->yaw : s->pitch) = std::nan("");
            if (chance(0.0005)) s->aim_yaw = std::nan("");
            if (chance(0.002)) s->connected = !s->connected;
            if (chance(0.01)) r.Send(Type::Goto, s->id(), uniform(rng) * 3, uniform(rng) * 3);
            if (chance(0.02)) r.Send(Type::Arm, s->id());
            if (chance(0.002)) r.Send(Type::Home, s->id());
        }
        if (chance(0.0005)) r.Send(Type::Disarm);
        r.Step();
        const auto s = r.Status();
        INFO("seed " << seed << " cycle " << i << " fault " << s.fault);
        REQUIRE(s.state != MotionState::Fault);  // the soft limits suffice, no trips
        for (int id : {1, 2}) {
            const double p = r.motors.sim.Get(id).position;
            furthest = std::max(furthest, std::abs(p));
            REQUIRE(std::abs(p) <= 0.505);
        }
        if (s.state == MotionState::Armed) ++armed_cycles;
        if (s.yaw.control == "aim") ++aiming;
        if (r.trigger.value > 0) {
            ++firing;
            REQUIRE(s.state == MotionState::Armed);
            REQUIRE((s.trigger.source == SourceId::Ps4 || s.trigger.source == SourceId::Web));
            const FakeSource& by = s.trigger.source == SourceId::Ps4 ? r.ps4 : r.web;
            REQUIRE((by.connected && by.trigger > 0));
        }
    }
    CHECK(armed_cycles > 200 * 20);
    CHECK(furthest > 0.45);  // the limits were really tested
    CHECK(aiming > 200);
    CHECK(firing > 200);
}

// ---------------------------------------------------------------------
// With the real thread
// ---------------------------------------------------------------------

TEST_CASE("thread: runs at rate, reports timing, stops the motors at the end") {
    Live r;
    MotionController mc(r.cfg, r.motors.Factory(), r.store, r.queue, {&r.ps4, &r.web});
    mc.Start();
    REQUIRE(r.Reaches(MotionState::Safe));
    r.Send(Type::Arm);
    REQUIRE(r.Reaches(MotionState::Armed));
    CHECK(r.Eventually([](const MotionStatus& s) { return s.loop_hz > 100 && s.loop_worst_ms > 0; }));
    CHECK(r.Status().loop_hz < 210);
    mc.Stop();
    CHECK(r.motors.sim.LastCommand(1).kind == MotorCommand::Kind::Stop);
    CHECK(r.motors.sim.LastCommand(2).kind == MotorCommand::Kind::Stop);
    CHECK(r.motors.open_now == 0);
    CHECK(r.Status().state == MotionState::Unavailable);
    std::string why;
    CHECK_FALSE(mc.Release("late", &why));
    mc.Reclaim();
    CHECK(r.motors.open_now == 0);
}

TEST_CASE("thread: a slow cycle is counted and not caught up") {
    Live r;
    struct Slow : FakeSource {
        using FakeSource::FakeSource;
        std::atomic<int> reads{0};
        std::atomic<bool> stall{false};
        SourceInput Read(Clock::time_point t) override {
            ++reads;
            if (stall.exchange(false)) std::this_thread::sleep_for(200ms);
            return FakeSource::Read(t);
        }
    } web(SourceId::Web);
    MotionController mc(r.cfg, r.motors.Factory(), r.store, r.queue, {&web});
    mc.Start();
    REQUIRE(r.Reaches(MotionState::Safe));
    const int before = web.reads;
    const auto t = Clock::now();
    web.stall = true;
    REQUIRE(r.Eventually([](const MotionStatus& s) { return s.overruns >= 1 && s.loop_worst_ms > 150; }));
    std::this_thread::sleep_for(100ms);
    // 200 ms stalled: those ~40 cycles must not be made up for.
    const double elapsed = std::chrono::duration<double>(Clock::now() - t).count();
    CHECK(web.reads - before < (elapsed - 0.2) * 200 + 10);
}

TEST_CASE("thread: loan and return from another thread") {
    Live r;
    MotionController mc(r.cfg, r.motors.Factory(), r.store, r.queue, {&r.ps4, &r.web});
    mc.Start();
    REQUIRE(r.Reaches(MotionState::Safe));
    std::string why;
    REQUIRE(mc.Release("bench", &why));
    CHECK(r.motors.open_now == 0);
    CHECK(r.Status().state == MotionState::OnLoan);
    mc.Reclaim();
    CHECK(r.motors.open_now == 1);
    CHECK(r.Status().state == MotionState::Safe);
}

TEST_CASE("no loan before the control thread exists") {
    Live r;
    MotionController mc(r.cfg, r.motors.Factory(), r.store, r.queue, {&r.ps4, &r.web});
    std::string why;
    CHECK_FALSE(mc.Release("early", &why));
    CHECK_THAT(why, ContainsSubstring("starting"));
    mc.Reclaim();
    CHECK(r.motors.opened == 0);
    mc.Start();
    REQUIRE(r.Reaches(MotionState::Safe));
    CHECK(mc.Release("later", &why));
}

TEST_CASE("thread: motors appear later") {
    Live r;
    r.motors.hat_present = false;
    MotionController mc(r.cfg, r.motors.Factory(), r.store, r.queue, {&r.ps4, &r.web});
    mc.Start();
    REQUIRE(r.Eventually([](const MotionStatus& s) { return s.fault == "no pi3hat detected"; }));
    r.motors.hat_present = true;
    CHECK(r.Reaches(MotionState::Safe));
}

TEST_CASE("bus factory") {
    CHECK(OpenMotorBus("sim") != nullptr);
    CHECK_THROWS_WITH(OpenMotorBus("none"), ContainsSubstring("disabled"));
    CHECK_THROWS_WITH(OpenMotorBus("servo"), ContainsSubstring("servo"));
}
