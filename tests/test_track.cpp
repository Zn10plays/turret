#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <cmath>
#include <deque>
#include <filesystem>
#include <random>
#include <thread>

#include <opencv2/core/utility.hpp>
#include <unistd.h>

#include "turret/camera/sim_camera.h"
#include "turret/core/config.h"
#include "turret/motion/gimbal.h"
#include "turret/motion/sim_motor_bus.h"
#include "turret/track/tracker.h"

using namespace turret;
using namespace turret::track;
using namespace std::chrono_literals;
using camera::SimScene;
using Catch::Approx;
namespace fs = std::filesystem;

namespace {

constexpr double kTau = 6.283185307179586;
using Clock = std::chrono::steady_clock;

// An axis as the gimbal's aim mode drives it: towards position and speed asked
// for, within its limits.
struct Axis {
    double max_speed, accel;
    double x = 0, v = 0;
    void Step(double dt, double at, double speed) {
        const double e = at - x;
        double want = speed + std::copysign(std::min(20 * std::abs(e), std::sqrt(1.6 * accel * std::abs(e))), e);
        want = std::clamp(want, -max_speed, max_speed);
        v += std::clamp(want - v, -accel * dt, accel * dt);
        x = std::clamp(x + v * dt, -0.5, 0.5);
    }
};

// Camera, tracker and gimbal in simulated time: 200 cycles a second, a picture
// every few of them that is processed `delay` after its exposure.
struct Loop {
    SimScene scene;
    CameraModel seen_through;               // what the scene is painted with
    CameraModel model;                      // what the tracker believes
    TrackConfig cfg;
    Follower follower{cfg};
    PoseHistory poses;
    Axis yaw{0.5, 4}, pitch{0.4, 1.5};
    camera::Roi roi{640, 480, 704, 304};
    std::vector<uint8_t> pixels = std::vector<uint8_t>(640 * 480);
    const Clock::time_point zero{100s};
    int cycle = 0;
    int cycles_per_picture = 2;             // 100 a second
    double delay = 0.008;                   // exposure to result
    double motor_delay = 0.012;             // aim to motion
    bool steer = true;
    double light = 1;
    struct Waiting { double ready; Picture p; };
    std::optional<Waiting> waiting;
    std::vector<uint8_t> shot;
    std::deque<std::optional<AimPoint>> commands;   // on their way to the motors

    // The real Gimbal with simulated motors instead of the two axes.
    std::unique_ptr<SimMotorBus> bus;
    std::unique_ptr<Gimbal> gimbal;
    void UseRealGimbal() {
        motor_delay = 0.005;
        bus = std::make_unique<SimMotorBus>(0.005);
        gimbal = std::make_unique<Gimbal>(ParseConfig("").motion.gimbal, *bus);
        REQUIRE(gimbal->Initialize());
        gimbal->Arm();
    }

    explicit Loop(const CameraModel& lens, TrackConfig c = {}) : scene(lens), seen_through(lens), model(lens), cfg(c) {}
    double t() const { return cycle * 0.005; }
    Clock::time_point At(double s) const { return zero + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(s)); }

    void Cycle() {
        poses.Add(At(t()), {yaw.x, pitch.x, yaw.v, pitch.v});
        if (waiting && t() >= waiting->ready) {
            waiting->p.gimbal = poses.Get(waiting->p.time);
            waiting->p.image.data = shot.data();
            follower.Process(waiting->p, model);
            waiting.reset();
        }
        if (cycle % cycles_per_picture == 0 && !waiting) {
            scene.Paint(pixels.data(), roi, {yaw.x, pitch.x}, t(), light);
            shot = pixels;
            Picture p;
            p.image = {shot.data(), roi.width, roi.height, size_t(roi.width), false, 1.0f};
            p.offset_x = roi.offset_x;
            p.offset_y = roi.offset_y;
            p.time = At(t());
            waiting = Waiting{t() + delay, p};
        }
        std::optional<AimPoint> aim;
        if (steer && follower.aim()) {
            // As Tracker::Read() does.
            aim = *follower.aim();
            aim->at = aim->After(std::chrono::duration<double>(At(t()) - aim->time).count() + motor_delay);
        }
        if (gimbal) {
            if (aim) gimbal->SetAim(aim->at.yaw, aim->at.pitch, aim->velocity.yaw, aim->velocity.pitch);
            gimbal->Update();
            yaw.x = gimbal->yaw().position;
            yaw.v = gimbal->yaw().velocity;
            pitch.x = gimbal->pitch().position;
            pitch.v = gimbal->pitch().velocity;
            ++cycle;
            return;
        }
        commands.push_back(aim);
        if (commands.size() > size_t(motor_delay / 0.005)) {
            const auto c = commands.front();
            commands.pop_front();
            yaw.Step(0.005, c ? c->at.yaw : yaw.x, c ? c->velocity.yaw : 0);
            pitch.Step(0.005, c ? c->at.pitch : pitch.x, c ? c->velocity.pitch : 0);
        }
        ++cycle;
    }
    // Pixels between the target and the crosshair right now.
    double Miss(const SimScene::Balloon& b) const {
        const auto p = seen_through.Project(b.At(t()), {yaw.x, pitch.x});
        return p ? std::hypot(p->x - model.crosshair.x, p->y - model.crosshair.y) : 1e9;
    }
    Pixel See(const SimScene::Balloon& b) const { return *seen_through.Project(b.At(t()), {yaw.x, pitch.x}); }
    bool Until(TrackState s, double seconds) {
        for (const double end = t() + seconds; t() < end; Cycle()) if (follower.state() == s) return true;
        return follower.state() == s;
    }
};

// Goes to and fro; its highest speed is swing * tau / period.
SimScene::Balloon Drifting(double speed, double swing = 0.1) {
    SimScene::Balloon b{{0, 0.03}, 0.003, 40};
    b.swing = {swing, 0};
    b.period = kTau * swing / speed;
    return b;
}

}  // namespace

TEST_CASE("a drifting target is kept under the crosshair") {
    const double rate = GENERATE(2, 7);                // 100 and 29 pictures a second
    Loop l(SimScene::DefaultLens());
    l.cycles_per_picture = static_cast<int>(rate);
    l.scene.balloons = {Drifting(0.05)};
    l.pitch.x = 0.02;
    l.follower.Start(l.See(l.scene.balloons[0]));
    REQUIRE(l.Until(TrackState::Track, 0.5));
    for (int i = 0; i < 300; ++i) l.Cycle();           // 1.5 s to get there
    double worst = 0, sum2 = 0;
    int n = 0;
    while (l.t() < 14) {                               // turns round once at least
        l.Cycle();
        const double e = l.Miss(l.scene.balloons[0]);
        worst = std::max(worst, e);
        sum2 += e * e;
        ++n;
        REQUIRE(l.follower.state() == TrackState::Track);
    }
    CAPTURE(rate, worst, std::sqrt(sum2 / n));
    CHECK(worst < 4);
    CHECK(std::sqrt(sum2 / n) < 1.5);
}

TEST_CASE("the real gimbal keeps a drifting target under the crosshair") {
    Loop l(SimScene::DefaultLens());
    l.UseRealGimbal();
    l.scene.balloons = {Drifting(0.05)};
    l.scene.balloons[0].centre.pitch = 0.02;
    l.follower.Start(l.See(l.scene.balloons[0]));
    REQUIRE(l.Until(TrackState::Track, 0.5));
    while (l.t() < 2) l.Cycle();
    double worst = 0;
    while (l.t() < 14) {
        l.Cycle();
        worst = std::max(worst, l.Miss(l.scene.balloons[0]));
        REQUIRE(l.follower.state() == TrackState::Track);
        REQUIRE(l.gimbal->armed());
    }
    CHECK(worst < 4);
}

TEST_CASE("a target at rest is approached without swinging, even with a wrong focal length") {
    const double wrong = GENERATE(0.7, 1.0, 1.4);
    Loop l(SimScene::DefaultLens());
    l.model.fx *= wrong;
    l.model.fy *= wrong;
    l.scene.balloons = {{{0.03, 0.02}, 0.003, 40}};
    l.follower.Start(l.See(l.scene.balloons[0]));
    REQUIRE(l.Until(TrackState::Track, 0.5));
    while (l.t() < 2.5) l.Cycle();
    double worst = 0;
    while (l.t() < 5) { l.Cycle(); worst = std::max(worst, l.Miss(l.scene.balloons[0])); }
    CAPTURE(wrong);
    CHECK(l.follower.state() == TrackState::Track);
    CHECK(worst < 2);
}

TEST_CASE("the gimbal's own movement is no movement of the target") {
    // Watching only, while somebody else swings the gimbal about.
    Loop l(SimScene::DefaultLens());
    l.steer = false;
    l.scene.balloons = {{{0.0, 0.02}, 0.003, 40}};
    l.follower.Start(l.See(l.scene.balloons[0]));
    REQUIRE(l.Until(TrackState::Track, 0.5));
    const double t0 = l.t();
    double worst = 0;
    while (l.t() < 8) {
        // Up to 0.19 rev/s: 14 pixels from one picture to the next.
        const double a = kTau * (l.t() - t0) / 1.0;
        const double x = 0.03 * std::sin(a);
        l.yaw.v = (x - l.yaw.x) / 0.005;
        l.yaw.x = x;
        l.Cycle();
        REQUIRE(l.follower.state() == TrackState::Track);
        const Angles d = l.follower.direction();
        worst = std::max(worst, std::hypot(d.yaw, d.pitch - 0.02) * kTau * l.model.fx);
    }
    CHECK(worst < 4);     // pixels
}

TEST_CASE("a short while behind something") {
    // Slowly, the visible part of it looks like a target that shrinks and stops.
    struct Case { double speed, post, width, level; int cycles; };
    const Case k = GENERATE(Case{0.05, 0.05, 0.008, 40, 2}, Case{0.02, 0.035, 0.0035, 40, 7}, Case{0.02, 0.035, 0.0035, 225, 7},
                            Case{0.02, 0.035, 0.006, 225, 2}, Case{0.03, 0.035, 0.012, 40, 7});
    CAPTURE(k.speed, k.width, k.level, k.cycles);
    Loop l(SimScene::DefaultLens());
    l.cycles_per_picture = k.cycles;
    l.scene.balloons = {Drifting(k.speed)};
    l.scene.balloons[0].level = k.level;
    l.scene.boards = {{{k.post, 0.03}, k.width, 0.05, 95, -1, true}};
    l.pitch.x = 0.02;
    l.follower.Start(l.See(l.scene.balloons[0]));
    REQUIRE(l.Until(TrackState::Track, 0.5));
    bool coasted = false;
    while (l.t() < (k.post + 0.02) / k.speed + 1) {
        l.Cycle();
        coasted |= l.follower.state() == TrackState::Coast;
        REQUIRE(l.follower.state() != TrackState::Off);
        if (l.t() > 1) REQUIRE(l.follower.aim());
    }
    if (k.width > 0.0061) CHECK(coasted);              // hidden altogether
    CHECK(l.follower.state() == TrackState::Track);
    // The dark side of the bright one is as bright as the sky: 4 pixels off.
    CHECK(l.Miss(l.scene.balloons[0]) < (k.level > 200 ? 6 : 4));
}

TEST_CASE("the drifting balloon of the simulated scene, past its post") {
    const int cycles = GENERATE(2, 7);
    Loop l(SimScene::DefaultLens());
    l.scene = SimScene::Default(l.model);
    l.cycles_per_picture = cycles;
    l.UseRealGimbal();
    const auto& b = l.scene.balloons[1];
    l.follower.Start(l.See(b));
    REQUIRE(l.Until(TrackState::Track, 0.5));
    while (l.t() < 16) {                       // all the way round
        l.Cycle();
        CAPTURE(cycles, l.t());
        REQUIRE(l.follower.state() != TrackState::Off);
    }
    CAPTURE(cycles);
    CHECK(l.follower.state() == TrackState::Track);
    CHECK(l.Miss(b) < 6);
}

TEST_CASE("lost for good: first the aim rests, then it ends") {
    Loop l(SimScene::DefaultLens());
    l.scene.balloons = {Drifting(0.05)};
    l.pitch.x = 0.02;
    l.follower.Start(l.See(l.scene.balloons[0]));
    REQUIRE(l.Until(TrackState::Track, 0.5));
    while (l.t() < 2) l.Cycle();
    l.scene.balloons.clear();
    REQUIRE(l.Until(TrackState::Coast, 0.1));
    CHECK(l.follower.aim()->velocity.yaw == Approx(0.05 * std::cos(0.5 * l.t())).margin(0.01));
    CHECK(l.follower.confidence() == 0);
    REQUIRE(l.Until(TrackState::Reacquire, 0.4));
    REQUIRE(l.follower.aim());
    CHECK(l.follower.aim()->velocity.yaw == 0);
    const double t0 = l.t(), rests = l.follower.aim()->at.yaw;
    while (l.t() < t0 + 1.9) l.Cycle();
    REQUIRE(l.follower.state() == TrackState::Reacquire);
    CHECK(l.follower.aim()->at.yaw == rests);
    REQUIRE(l.Until(TrackState::Off, 0.4));
    CHECK_FALSE(l.follower.aim());
    CHECK(l.follower.message() == "the target was lost");
}

TEST_CASE("found again somewhere else") {
    Loop l(SimScene::DefaultLens());
    l.scene.balloons = {{{0.0, 0.02}, 0.003, 40}};
    l.follower.Start(l.See(l.scene.balloons[0]));
    REQUIRE(l.Until(TrackState::Track, 0.5));
    while (l.t() < 1.5) l.Cycle();
    auto b = l.scene.balloons[0];
    l.scene.balloons.clear();
    REQUIRE(l.Until(TrackState::Reacquire, 0.5));
    while (l.t() < 2) l.Cycle();
    b.centre.yaw = 0.018;                                 // 165 pixels to the right
    l.scene.balloons = {b};
    REQUIRE(l.Until(TrackState::Track, 1.5));
    while (l.t() < 5) l.Cycle();
    CHECK(l.Miss(b) < 2);
}

TEST_CASE("too fast a target is let go") {
    TrackConfig slow;
    slow.max_speed = 0.1;
    Loop l(SimScene::DefaultLens(), slow);
    auto b = Drifting(0.2, 0.2);
    b.centre.yaw = -0.01;
    l.scene.balloons = {b};
    l.pitch.x = 0.02;
    l.follower.Start(l.See(b));
    REQUIRE(l.Until(TrackState::Off, 1));
    CHECK(l.follower.message() == "the target is too fast");
}

TEST_CASE("nothing there") {
    Loop l(SimScene::DefaultLens());
    l.pitch.x = 0.1;
    l.follower.Start({1000, 500});
    l.Until(TrackState::Off, 1);
    CHECK(l.follower.state() == TrackState::Off);
    CHECK(l.follower.message() == "there is nothing to follow at this point");
}

TEST_CASE("a new calibration while following") {
    Loop l(SimScene::DefaultLens());
    CameraModel old = CameraModel::FromLens(2048, 1088, 8, 5.5);
    const CameraModel right = l.model;
    l.model = old;
    l.scene.balloons = {Drifting(0.05)};
    l.pitch.x = 0.02;
    l.follower.Start(l.See(l.scene.balloons[0]));
    REQUIRE(l.Until(TrackState::Track, 0.5));
    while (l.t() < 3) l.Cycle();
    l.model = right;
    while (l.t() < 5) {
        l.Cycle();
        REQUIRE(l.follower.state() == TrackState::Track);   // not even one picture lost
        REQUIRE(std::abs(l.follower.aim()->velocity.yaw) < 0.08);
    }
    CHECK(l.Miss(l.scene.balloons[0]) < 4);
}

// ---------------------------------------------------------------------
// The whole Tracker, in real time, with the simulated camera
// ---------------------------------------------------------------------

namespace {

template <typename F>
bool Eventually(F f, std::chrono::milliseconds timeout = 5s) {
    const auto end = Clock::now() + timeout;
    while (Clock::now() < end) {
        if (f()) return true;
        std::this_thread::sleep_for(5ms);
    }
    return f();
}

struct Rig {
    std::string dir;
    std::shared_ptr<camera::SimWorld> world = std::make_shared<camera::SimWorld>(1);
    StateStore state;
    PoseHistory poses;
    CameraModel lens = SimScene::DefaultLens();
    TrackConfig cfg;
    std::mutex m;
    std::vector<Observation> seen;
    std::unique_ptr<camera::CameraManager> cameras;
    std::unique_ptr<Tracker> tracker;
    // The gimbal: stands still, but reports its position like the motion thread.
    std::atomic<bool> stop{false}, no_pose{false}, armed{true};
    std::thread motion;
    const Angles balloon, at;

    // The gimbal is at this yaw, with a balloon 0.01 rev right of and above it.
    explicit Rig(double yaw = 0) : balloon{yaw + 0.01, 0.01}, at{yaw, 0} {
        cv::setNumThreads(1);
        std::string t = (fs::temp_directory_path() / "turret-track-XXXXXX").string();
        dir = ::mkdtemp(t.data());
        SimScene scene(lens);
        scene.balloons = {{balloon, 0.003, 40}};
        world->SetScene(std::make_shared<SimScene>(scene), [this] { return poses.Get(Clock::now()); });
        CamerasConfig c;
        c.driver = "sim";
        c.default_preset = "fast";
        c.presets = {{"fast", 640, 480, 2000, -1, 0}};
        c.snapshot_dir = dir;
        c.hotplug_poll_s = 0.05;
        motion = std::thread([this] {
            while (!stop) {
                if (!no_pose) poses.Add(Clock::now(), {at.yaw, at.pitch, 0, 0});
                MotionStatus s;
                s.state = armed ? MotionState::Armed : MotionState::Safe;
                state.SetMotion(s);
                std::this_thread::sleep_for(5ms);
            }
        });
        cameras = std::make_unique<camera::CameraManager>(c, dir, state, std::make_unique<camera::SimDriver>(world));
        cameras->Start();
        tracker = std::make_unique<Tracker>(cfg, Tracker::Deps{cameras.get(), &poses, [this](const std::string&) { return lens; },
                                                               [this](const Observation& o) { std::lock_guard<std::mutex> l(m); seen.push_back(o); },
                                                               &state});
        tracker->Start();
    }
    ~Rig() {
        tracker.reset();
        cameras.reset();
        stop = true;
        motion.join();
        std::error_code ec;
        fs::remove_all(dir, ec);
    }
    TrackStatus s() const { return state.Get().track; }
    bool Streams() { return Eventually([&] { return state.Get().vision.cameras.at(1).state == CameraState::Streaming; }); }
    bool Lock(bool steer = true) {
        const Pixel p = *lens.Project(balloon, at);
        std::string e;
        return Streams() && Eventually([&] { return state.Get().motion.state == (armed ? MotionState::Armed : MotionState::Safe); }) &&
               tracker->Lock("right", p.x, p.y, std::nullopt, steer, SourceId::Web, &e);
    }
    SourceInput Read() { return tracker->Read(Clock::now()); }
    bool Aims() { return Eventually([&] { return Read().kind == SourceInput::Kind::Aim; }); }
    size_t observations() { std::lock_guard<std::mutex> l(m); return seen.size(); }
};

}  // namespace

TEST_CASE("locks, aims and is dropped") {
    Rig r;
    CHECK(r.s().enabled);
    std::string e;
    CHECK_FALSE(r.tracker->Lock("left", 1000, 500, std::nullopt, true, SourceId::Web, &e));
    CHECK(e == "the left camera is not delivering images");
    REQUIRE(r.Streams());
    CHECK_FALSE(r.tracker->Lock("right", 5, 5, std::nullopt, true, SourceId::Web, &e));
    CHECK(e == "this point is outside the picture");
    CHECK_FALSE(r.tracker->Lock("right", std::nan(""), 5, std::nullopt, true, SourceId::Web, &e));
    CHECK_FALSE(r.Read().connected);

    REQUIRE(r.Lock());
    // At rest at first, so that the arbiter accepts it as a source.
    const SourceInput first = r.Read();
    CHECK(first.connected);
    CHECK_FALSE(first.moving());
    REQUIRE(r.Aims());
    const SourceInput in = r.Read();
    const Angles want = r.lens.AimAt({0.01, 0.01});
    CHECK(in.yaw == Approx(want.yaw).margin(3e-4));
    CHECK(in.pitch == Approx(want.pitch).margin(3e-4));
    CHECK(std::abs(in.yaw_vel) < 0.02);
    CHECK(in.trigger == 0);
    REQUIRE(Eventually([&] { return r.s().steering && r.s().state == TrackState::Track; }));
    CHECK(r.s().yaw == Approx(0.01).margin(3e-4));
    CHECK(r.s().width == Approx(2 * 0.003 * kTau * r.lens.fx).epsilon(0.15));
    CHECK(Eventually([&] { return r.s().fps > 10 && r.s().latency_ms > 0; }));
    REQUIRE(Eventually([&] { return r.observations() > 5; }));
    {
        std::lock_guard<std::mutex> l(r.m);
        CHECK(r.seen.back().camera == "right");
        CHECK(r.lens.WorldDirection(r.seen.back().pixel, {0, 0}).yaw == Approx(0.01).margin(2e-4));
        CHECK(r.seen.back().confidence >= 0.5);
    }

    r.tracker->Drop();
    CHECK_FALSE(r.Read().connected);
    REQUIRE(Eventually([&] { return r.s().state == TrackState::Off; }));
    CHECK_FALSE(r.s().steering);
    // And no more pictures are looked at.
    std::this_thread::sleep_for(100ms);
    const size_t n = r.observations();
    std::this_thread::sleep_for(200ms);
    CHECK(r.observations() == n);
}

TEST_CASE("arming never starts a movement") {
    Rig r;
    r.armed = false;
    REQUIRE(r.Lock());
    REQUIRE(Eventually([&] { return r.s().state == TrackState::Track; }));
    CHECK_FALSE(r.s().steering);
    CHECK(r.s().message == "only watching: the gimbal is not armed");
    r.armed = true;
    std::this_thread::sleep_for(200ms);
    CHECK_FALSE(r.Read().connected);

    // Disarmed in between, without the tracker being told.
    REQUIRE(r.Lock());
    REQUIRE(r.Aims());
    r.armed = false;
    REQUIRE(Eventually([&] { return !r.Read().connected; }));
    r.armed = true;
    std::this_thread::sleep_for(200ms);
    CHECK_FALSE(r.Read().connected);
    CHECK(r.s().state == TrackState::Track);
}

TEST_CASE("moved by hand it goes on watching") {
    Rig r;
    REQUIRE(r.Lock());
    REQUIRE(r.Aims());
    REQUIRE(Eventually([&] { return r.s().steering; }));
    r.tracker->Overridden();
    CHECK_FALSE(r.Read().connected);
    REQUIRE(Eventually([&] { return !r.s().steering; }));
    CHECK(r.s().message == "no longer steering: the gimbal was moved by hand");
    const size_t n = r.observations();
    CHECK(Eventually([&] { return r.observations() > n + 5; }));
    CHECK(r.s().state == TrackState::Track);
    CHECK_FALSE(r.Read().connected);
}

TEST_CASE("steering ends without pictures and without a gimbal position") {
    Rig r;
    REQUIRE(r.Lock());
    REQUIRE(r.Aims());
    SECTION("pictures") {
        r.world->SetStalled("SIM-1", true);
        REQUIRE(Eventually([&] { return !r.Read().connected; }, 600ms));
        REQUIRE(Eventually([&] { return r.s().state == TrackState::Off; }, 2s));
        CHECK(r.s().message == "the camera stopped delivering images");
    }
    SECTION("position") {
        r.no_pose = true;
        REQUIRE(Eventually([&] { return !r.Read().connected; }, 600ms));
        REQUIRE(Eventually([&] { return !r.s().steering; }));
        CHECK(r.s().message == "only watching: the position of the gimbal is not known");
        CHECK(r.s().state == TrackState::Track);
        // Coming back it is still watching only.
        r.no_pose = false;
        std::this_thread::sleep_for(300ms);
        CHECK_FALSE(r.Read().connected);
        CHECK(r.s().state == TrackState::Track);
    }
}

TEST_CASE("no steering when the crosshair is outside the picture") {
    Rig r;
    r.lens.crosshair = {100, 100};
    REQUIRE(r.Lock());
    REQUIRE(Eventually([&] { return r.s().state == TrackState::Track; }));
    CHECK(Eventually([&] { return !r.s().steering && r.s().message.find("crosshair") != std::string::npos; }));
    CHECK_FALSE(r.Read().connected);
}

TEST_CASE("while calibrating it only watches") {
    Rig r;
    CalibrationStatus c;
    c.running = "right";
    SECTION("locked on during it") {
        r.state.SetCalibration(c);
        REQUIRE(r.Lock());
    }
    SECTION("started while steering") {
        REQUIRE(r.Lock());
        REQUIRE(r.Aims());
        CHECK(r.Read().person == SourceId::Web);
        r.state.SetCalibration(c);
    }
    CHECK(Eventually([&] { return r.s().state == TrackState::Track && !r.s().steering && r.s().message.find("calibrate") != std::string::npos; }));
    CHECK_FALSE(r.Read().connected);
}

TEST_CASE("a target beyond the travel limits is said to be so") {
    Rig r(0.5);                                    // the end of the travel
    REQUIRE(r.Lock());
    REQUIRE(r.Aims());
    CHECK(r.Read().yaw > 0.505);                   // and not at -0.49, all the way round
    REQUIRE(Eventually([&] { return r.s().message == "the target is beyond the travel limits"; }));
    CHECK(r.s().steering);
}

TEST_CASE("locking and dropping in quick succession") {
    Rig r;
    REQUIRE(r.Streams());
    const Pixel p = *r.lens.Project({0.01, 0.01}, {});
    std::string e;
    for (int i = 0; i < 100; ++i) {
        REQUIRE(r.tracker->Lock("right", p.x + i % 5, p.y, std::nullopt, i % 2 == 1, SourceId::Web, &e));
        r.Read();
        std::this_thread::sleep_for(std::chrono::milliseconds(i % 7 * 6));
        if (i % 3 == 0) r.tracker->Drop();
    }
    REQUIRE(r.Lock());
    CHECK(r.Aims());
}
