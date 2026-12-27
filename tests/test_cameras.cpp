#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>

#include <opencv2/core/utility.hpp>
#include <opencv2/imgcodecs.hpp>
#include <unistd.h>

#include "turret/camera/camera_manager.h"
#include "turret/camera/sim_camera.h"
#include "turret/camera/upright_camera.h"
#include "turret/stream/frame_note.h"

using namespace turret;
using namespace turret::camera;
using namespace std::chrono_literals;
namespace fs = std::filesystem;

namespace {

template <typename F>
bool Eventually(F f, std::chrono::milliseconds timeout = 5s) {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
        if (f()) return true;
        std::this_thread::sleep_for(5ms);
    }
    return f();
}

struct TempDir {
    TempDir() {
        std::string t = (fs::temp_directory_path() / "turret-cam-XXXXXX").string();
        path = ::mkdtemp(t.data());
    }
    ~TempDir() { std::error_code ec; fs::remove_all(path, ec); }
    std::string path;
};

struct Rigged {
    TempDir dir;
    std::shared_ptr<SimWorld> world;
    StateStore state;
    CamerasConfig cfg;
    CameraManagerTiming timing;
    std::unique_ptr<CameraManager> m;

    explicit Rigged(int count, bool start = true) : world(std::make_shared<SimWorld>(count)) {
        cv::setNumThreads(1);
        cfg.driver = "sim";
        cfg.hotplug_poll_s = 0.05;
        cfg.default_preset = "fast";
        cfg.presets = {{"full", 0, 0, 2000, -1, 0}, {"fast", 640, 480, 2000, -1, 0}};
        cfg.snapshot_dir = dir.path + "/snaps";
        cfg.snapshot_min_free_mb = 0;
        timing.sync_timeout = 0.5;
        timing.stall_timeout = 0.5;
        timing.backoff_min = 0.1;
        timing.backoff_max = 1.0;
        timing.healthy = 0.3;
        if (start) Start();
    }
    void Start() {
        m = std::make_unique<CameraManager>(cfg, dir.path + "/state", state, std::make_unique<SimDriver>(world), timing);
        m->Start();
    }
    VisionStatus v() const { return state.Get().vision; }
    CameraStatus left() const { return v().cameras.at(0); }
    CameraStatus right() const { return v().cameras.at(1); }
    bool Mode(const std::string& mode) { return Eventually([&] { return v().mode == mode; }); }
    bool Streams(int i) {
        const auto before = v().cameras.at(i).frames;
        return Eventually([&] {
            const auto c = v().cameras.at(i);
            return c.state == CameraState::Streaming && c.frames > before + 2;
        });
    }
};

}  // namespace

TEST_CASE("ROI fitting") {
    CameraLimits l;
    l.width_max = 2048; l.height_max = 1088;
    l.width_min = l.width_inc = l.offset_x_inc = 16;
    l.height_min = l.height_inc = l.offset_y_inc = 2;
    Roi r = FitRoi({0, 0, -1, -1}, l);
    CHECK((r.width == 2048 && r.height == 1088 && r.offset_x == 0 && r.offset_y == 0));
    r = FitRoi({641, 481, -1, -1}, l);
    CHECK((r.width == 640 && r.height == 480 && r.offset_x == 704 && r.offset_y == 304));
    r = FitRoi({640, 480, 5000, 5000}, l);
    CHECK((r.offset_x == 1408 && r.offset_y == 608));
    r = FitRoi({1, 9999, 9, 0}, l);
    CHECK((r.width == 16 && r.height == 1088 && r.offset_x == 16));
}

TEST_CASE("the simulated scene stays where it is when the gimbal turns") {
    const CameraModel lens = SimScene::DefaultLens();
    SimScene scene(lens);
    scene.sky = scene.ground = 150;
    scene.balloons = {{{0.02, 0.01}, 0.003, 20}};
    auto world = std::make_shared<SimWorld>(1);
    std::mutex m;
    Pose gimbal;
    Frame last;
    std::vector<uint8_t> pixels;
    world->SetScene(std::make_shared<SimScene>(scene), [&]() -> std::optional<Pose> {
        std::lock_guard<std::mutex> l(m);
        return gimbal;
    });
    CameraConfig c;
    c.serial = "SIM-1";
    c.roi = {640, 480, -1, -1};
    SimCamera cam(world, c);
    REQUIRE(cam.Open());
    REQUIRE(cam.Configure(c));
    REQUIRE(cam.Start([&](const Frame& f) {
        std::lock_guard<std::mutex> l(m);
        last = f;
        last.owner.reset();
        pixels.assign(f.data, f.data + f.size);
    }));
    for (const Angles at : {Angles{0, 0}, Angles{0.03, 0.005}, Angles{0.01, 0.03}}) {
        {
            std::lock_guard<std::mutex> l(m);
            gimbal = {at.yaw, at.pitch, 0, 0};
        }
        const auto since = std::chrono::steady_clock::now();
        REQUIRE(Eventually([&] { std::lock_guard<std::mutex> l(m); return last.exposure_time > since; }));
        std::lock_guard<std::mutex> l(m);
        CHECK(last.exposure_time <= last.host_time);
        double x = 0, y = 0, n = 0;
        for (int i = 0; i < 640 * 480; ++i) {
            if (pixels[i] > 85) continue;
            x += i % 640; y += i / 640; ++n;
        }
        REQUIRE(n > 500);
        const auto want = lens.Project({0.02, 0.01}, at);
        REQUIRE(want);
        CHECK(std::hypot(x / n + last.offset_x - want->x, y / n + last.offset_y - want->y) < 1);
    }
    cam.Close();
}

TEST_CASE("no camera, then one, then two, then one, then none") {
    Rigged t(0);
    CHECK(t.v().enabled);
    REQUIRE(t.v().cameras.size() == 2);
    std::string e;
    CHECK_FALSE(t.m->RequestSnapshot(&e));
    CHECK_FALSE(t.m->ApplySettings("left", CameraSettings{16}, &e));
    CHECK(t.v().mode == "none");

    t.world->Plug("A");
    REQUIRE(t.Mode("mono"));
    REQUIRE(t.Streams(1));  // right is filled first
    CHECK(t.left().state == CameraState::Absent);
    CHECK(t.right().serial == "A");
    CHECK(t.right().roi.width == 640);
    CHECK(t.right().sensor_width == 2048);

    t.world->Plug("B");
    REQUIRE(t.Mode("stereo"));
    REQUIRE(Eventually([&] { return t.v().sync == "cable" && t.v().pair_hz > 5; }));
    CHECK(t.left().serial == "B");
    CHECK(t.right().serial == "A");

    // Unplugging either side leaves the other running, on its own side.
    SECTION("right first") {
        t.world->Unplug("A");
        REQUIRE(t.Mode("mono"));
        CHECK(t.right().state == CameraState::Absent);
        REQUIRE(t.Streams(0));
        CHECK(t.left().serial == "B");
        t.world->Plug("A");
        REQUIRE(t.Mode("stereo"));
        CHECK(t.left().serial == "B");
        t.world->Unplug("B");
        REQUIRE(Eventually([&] { return t.left().state == CameraState::Absent; }));
        REQUIRE(t.Streams(1));
        t.world->Unplug("A");
    }
    SECTION("left first") {
        t.world->Unplug("B");
        REQUIRE(t.Mode("mono"));
        REQUIRE(t.Streams(1));
        t.world->Unplug("A");
        REQUIRE(t.Mode("none"));
        // Coming back alone, B is still the left camera.
        t.world->Plug("B");
        REQUIRE(t.Streams(0));
        CHECK(t.right().state == CameraState::Absent);
        t.world->Unplug("B");
    }
    REQUIRE(t.Mode("none"));
    CHECK(t.left().error.empty());
    CHECK(t.right().error.empty());
    CHECK(t.v().want_streaming);
}

TEST_CASE("configured serials decide the roles") {
    Rigged t(0, false);
    t.cfg.right_serial = "R";
    t.Start();
    t.world->Plug("X");
    REQUIRE(t.Streams(0));
    CHECK(t.left().serial == "X");
    t.world->Plug("R");
    REQUIRE(t.Mode("stereo"));
    CHECK(t.right().serial == "R");
}

TEST_CASE("streaming switch and settings survive a replug") {
    Rigged t(1);
    REQUIRE(t.Streams(1));
    std::string e;
    CameraSettings s;
    s.width = 320; s.height = 240; s.exposure_us = 1234;
    REQUIRE(t.m->ApplySettings("", s, &e));
    REQUIRE(Eventually([&] { return t.right().roi.width == 320 && t.right().exposure_us == 1234; }));
    CHECK(t.v().preset.empty());
    t.m->SetStreaming(false);
    REQUIRE(Eventually([&] { return t.right().state == CameraState::Idle; }));
    t.world->Unplug("SIM-1");
    REQUIRE(t.Mode("none"));
    t.world->Plug("SIM-1");
    REQUIRE(t.Mode("mono"));
    CHECK(Eventually([&] { return t.right().state == CameraState::Idle && t.right().roi.width == 320; }));
    // Settings also work while idle.
    REQUIRE(t.m->ApplyPreset("full", &e));
    CHECK(Eventually([&] { return t.right().roi.width == 2048; }));
    t.m->SetStreaming(true);
    CHECK(t.Streams(1));
}

TEST_CASE("a camera that cannot be opened leaves the other alone") {
    Rigged t(1);
    REQUIRE(t.Streams(1));
    t.world->SetFailOpen("B", true);
    t.world->Plug("B");
    REQUIRE(Eventually([&] { return t.left().state == CameraState::Error; }));
    CHECK(t.left().error == "simulated open failure");
    std::this_thread::sleep_for(500ms);
    CHECK(t.world->open_count("SIM-1") == 1);
    CHECK(t.right().state == CameraState::Streaming);
    CHECK(t.v().mode == "mono");
    t.world->SetFailOpen("B", false);
    CHECK(t.Mode("stereo"));
    CHECK(t.left().error.empty());
}

TEST_CASE("a camera without images never interrupts the good one") {
    Rigged t(1);
    REQUIRE(t.Streams(1));
    std::atomic<int64_t> last{0}, worst{0};
    auto sub = t.m->Subscribe("gaps", [&](const FrameSet& f) {
        const int64_t now = f.right.host_time.time_since_epoch().count(), prev = last.exchange(now);
        if (prev) worst = std::max(worst.load(), now - prev);
    });
    t.world->SetStalled("B", true);
    t.world->Plug("B");
    REQUIRE(Eventually([&] { return t.left().state == CameraState::Error; }));
    REQUIRE(Eventually([&] { return t.world->open_count("B") >= 3; }, 10s));  // retried
    CHECK(worst < std::chrono::nanoseconds(300ms).count());
    t.world->SetStalled("B", false);
    CHECK(t.Mode("stereo"));
}

TEST_CASE("one of a running pair goes silent") {
    Rigged t(2);
    const int bad = GENERATE(0, 1);
    REQUIRE(Eventually([&] { return t.v().sync == "cable"; }));
    const std::string serial = t.v().cameras.at(bad).serial;
    t.world->SetStalled(serial, true);
    REQUIRE(Eventually([&] { return t.v().cameras.at(bad).state == CameraState::Error; }));
    REQUIRE(t.Streams(1 - bad));
    t.world->SetStalled(serial, false);
    CHECK(t.Mode("stereo"));
}

TEST_CASE("sync cable not wired") {
    Rigged t(2, false);
    t.world->SetCableWired(false);
    SECTION("auto falls back to free-running pairs") {
        t.Start();
        REQUIRE(t.Mode("stereo"));
        REQUIRE(Eventually([&] { return t.v().pair_hz > 5; }));
        CHECK(t.v().sync == "not-synced");
        CHECK(t.left().state == CameraState::Streaming);
        CHECK(t.right().state == CameraState::Streaming);
        // Switching off and on tries the cable again.
        t.world->SetCableWired(true);
        t.m->SetStreaming(false);
        t.m->SetStreaming(true);
        std::this_thread::sleep_for(100ms);
        t.m->SetStreaming(false);
        REQUIRE(Eventually([&] { return t.right().state == CameraState::Idle; }));
        t.m->SetStreaming(true);
        CHECK(Eventually([&] { return t.v().sync == "cable"; }));
    }
    SECTION("forced cable reports the problem and recovers") {
        t.cfg.sync = "cable";
        t.Start();
        REQUIRE(Eventually([&] { return t.right().error.find("cable") != std::string::npos; }));
        CHECK(t.left().state == CameraState::Streaming);
        t.world->SetCableWired(true);
        CHECK(Eventually([&] { return t.v().sync == "cable" && t.right().error.empty(); }));
    }
}

TEST_CASE("software and free sync") {
    Rigged t(2, false);
    const std::string sync = GENERATE("software", "free");
    t.cfg.sync = sync;
    t.Start();
    REQUIRE(Eventually([&] { return t.v().pair_hz > 5; }));
    CHECK(t.v().sync == (sync == "software" ? "software" : "not-synced"));
}

TEST_CASE("settings are validated") {
    Rigged t(1);
    REQUIRE(t.Streams(1));
    std::string e;
    auto bad = [&](auto set) {
        CameraSettings s;
        set(s);
        e.clear();
        return !t.m->ApplySettings("", s, &e) && !e.empty();
    };
    const double nan = std::numeric_limits<double>::quiet_NaN(), inf = std::numeric_limits<double>::infinity();
    CHECK(bad([&](auto& s) { s.exposure_us = nan; }));
    CHECK(bad([&](auto& s) { s.exposure_us = inf; }));
    CHECK(bad([&](auto& s) { s.exposure_us = 0; }));
    CHECK(bad([&](auto& s) { s.gain_db = -3; }));
    CHECK(bad([&](auto& s) { s.frame_rate_hz = -1; }));
    CHECK(bad([&](auto& s) { s.width = -5; }));
    CHECK(bad([&](auto& s) { s.height = 1000000; }));
    CHECK_FALSE(t.m->ApplySettings("nope", {}, &e));
    CHECK_FALSE(t.m->ApplyPreset("nope", &e));
    CHECK(t.right().exposure_us == 2000);
    CHECK(t.v().preset == "fast");

    CameraSettings s;
    s.auto_exposure = true;
    REQUIRE(t.m->ApplySettings("right", s, &e));
    CHECK(Eventually([&] { return t.right().auto_exposure; }));
    CameraSettings manual;
    manual.exposure_us = 700;
    REQUIRE(t.m->ApplySettings("right", manual, &e));
    CHECK(Eventually([&] { return !t.right().auto_exposure && t.right().exposure_us == 700; }));
}

namespace {

// Gives out one picture whose pixels say where on the sensor they are.
struct NumberedCamera : Camera {
    CameraConfig c;
    CameraLimits l;
    FrameCallback cb;
    std::vector<uint8_t> pixels;
    NumberedCamera() {
        l.width_max = 64; l.height_max = 40;
        l.width_min = l.width_inc = l.offset_x_inc = 16;
        l.height_min = l.height_inc = l.offset_y_inc = 2;
    }
    static uint8_t At(int x, int y) { return static_cast<uint8_t>((x * 7 + y * 31) % 251); }
    void Shoot(size_t stride) {
        const Roi r = c.roi;
        pixels.assign(stride * r.height, 255);
        for (int y = 0; y < r.height; ++y)
            for (int x = 0; x < r.width; ++x) pixels[y * stride + x] = At(r.offset_x + x, r.offset_y + y);
        Frame f;
        f.data = pixels.data(); f.size = pixels.size(); f.stride = stride;
        f.width = r.width; f.height = r.height; f.offset_x = r.offset_x; f.offset_y = r.offset_y;
        f.pixel_format = "Mono8";
        cb(f);
    }
    bool Open() override { return true; }
    void Close() override {}
    bool IsOpen() const override { return true; }
    bool IsRemoved() const override { return false; }
    std::string last_error() const override { return "inner"; }
    bool Configure(const CameraConfig& n) override { c = n; c.roi = FitRoi(n.roi, l); return true; }
    CameraConfig config() const override { return c; }
    bool Start(FrameCallback f) override { cb = std::move(f); return true; }
    void Stop() override {}
    bool IsGrabbing() const override { return cb != nullptr; }
    bool SetRoiOffset(int x, int y) override { c.roi.offset_x = x; c.roi.offset_y = y; return true; }
    bool SetExposure(double) override { return true; }
    bool SetGain(double) override { return true; }
    bool SoftwareTrigger() override { return true; }
    CameraInfo info() const override { return {}; }
    double ResultingFrameRate() const override { return 0; }
    int SensorWidth() const override { return l.width_max; }
    int SensorHeight() const override { return l.height_max; }
    CameraLimits limits() const override { return l; }
    CameraReadings Readings() const override { return {}; }
};

}  // namespace

TEST_CASE("a camera mounted upside down gives upright pictures and positions") {
    auto owned = std::make_unique<NumberedCamera>();
    NumberedCamera& inner = *owned;
    UprightCamera cam(std::move(owned));
    CameraConfig c;
    c.roi = {32, 10, 16, 4};
    c.upside_down = GENERATE(false, true);
    REQUIRE(cam.Configure(c));
    Roi r = cam.config().roi;
    CHECK((r.width == 32 && r.height == 10 && r.offset_x == 16 && r.offset_y == 4));
    CHECK(inner.c.roi.offset_y == (c.upside_down ? 26 : 4));
    std::vector<Frame> got;
    REQUIRE(cam.Start([&](const Frame& f) { got.push_back(f); }));
    const auto right = [&](const Frame& f) {
        bool ok = f.valid();
        for (int y = 0; ok && y < f.height; ++y)
            for (int x = 0; ok && x < f.width; ++x) {
                const int sx = f.offset_x + x, sy = f.offset_y + y;
                ok = f.data[y * f.stride + x] ==
                     (c.upside_down ? NumberedCamera::At(63 - sx, 39 - sy) : NumberedCamera::At(sx, sy));
            }
        return ok;
    };
    inner.Shoot(32);
    CHECK(right(got.at(0)));
    CHECK((got[0].offset_x == 16 && got[0].offset_y == 4));
    REQUIRE(cam.SetRoiOffset(0, 8));
    r = cam.config().roi;
    CHECK((r.offset_x == 0 && r.offset_y == 8));
    inner.Shoot(48);   // padded rows
    CHECK(right(got.at(1)));
    CHECK((got[1].offset_x == 0 && got[1].offset_y == 8));
    if (c.upside_down) CHECK(right(got[0]) == true);   // a held picture is not overwritten
}

TEST_CASE("formats that cannot be turned are refused") {
    UprightCamera cam(std::make_unique<NumberedCamera>());
    CameraConfig c;
    c.pixel_format = "Mono12p";
    CHECK(cam.Configure(c));
    c.upside_down = true;
    CHECK_FALSE(cam.Configure(c));
    CHECK(cam.last_error().find("Mono12p") != std::string::npos);
}

TEST_CASE("upside down is kept for the next start, and apart from presets") {
    Rigged t(1);
    REQUIRE(t.Streams(1));
    std::string e;
    CameraSettings s;
    s.offset_x = 160; s.offset_y = 100;
    REQUIRE(t.m->ApplySettings("right", s, &e));
    REQUIRE(t.m->SavePreset("mine", &e));
    REQUIRE(Eventually([&] { return t.right().roi.offset_x == 160; }));
    CameraSettings turn;
    turn.upside_down = true;
    REQUIRE(t.m->ApplySettings("right", turn, &e));
    REQUIRE(Eventually([&] { return t.right().upside_down; }));
    // The same part of the sensor, seen the other way round.
    CHECK((t.right().roi.offset_x == 2048 - 640 - 160 && t.right().roi.offset_y == 1088 - 480 - 100));
    CHECK(t.v().preset == "mine");
    CHECK_FALSE(t.left().upside_down);
    CHECK(t.Streams(1));
    REQUIRE(t.m->ApplyPreset("fast", &e));
    REQUIRE(Eventually([&] { return t.v().preset == "fast"; }));
    CHECK(t.right().upside_down);

    t.m.reset();
    t.Start();
    REQUIRE(t.Streams(1));
    CHECK(t.right().upside_down);
    turn.upside_down = false;
    REQUIRE(t.m->ApplySettings("", turn, &e));
    CHECK(Eventually([&] { return !t.right().upside_down; }));

    t.m.reset();
    std::ofstream(t.dir.path + "/state/cameras.yaml") << "right: [";
    t.Start();
    REQUIRE(t.Streams(1));
    CHECK_FALSE(t.right().upside_down);
}

TEST_CASE("live changes and bursts") {
    Rigged t(1);
    REQUIRE(t.Streams(1));
    std::string e;
    // Frame numbers restart with the stream: they show whether it restarted.
    std::atomic<uint64_t> prev{0};
    std::atomic<int> restarts{0};
    auto sub = t.m->Subscribe("restarts", [&](const FrameSet& f) {
        if (f.right.frame_number < prev.exchange(f.right.frame_number)) ++restarts;
    });
    REQUIRE(Eventually([&] { return prev > 3; }));
    for (int i = 0; i < 300; ++i) {
        CameraSettings s;
        s.offset_x = i * 4; s.offset_y = i; s.exposure_us = 1000 + i; s.gain_db = i / 100.0;
        REQUIRE(t.m->ApplySettings("right", s, &e));
    }
    REQUIRE(Eventually([&] { return t.right().roi.offset_x == 1200 && t.right().exposure_us == 1299; }));
    CHECK(t.right().roi.offset_y == 298);
    CHECK(restarts == 0);
    // Small nudges add up although the sensor moves in steps of 16.
    for (int i = 0; i < 8; ++i) t.m->NudgeRoi(-4, 0);
    CHECK(Eventually([&] { return t.right().roi.offset_x == 1168; }));
    t.m->NudgeRoi(std::numeric_limits<int>::max(), std::numeric_limits<int>::min());
    CHECK(Eventually([&] { return t.right().roi.offset_x == 1408 && t.right().roi.offset_y == 0; }));

    for (int i = 1; i <= 200; ++i) {
        CameraSettings s;
        s.width = 16 * (i % 60 + 1);
        s.height = 100 + i;
        REQUIRE(t.m->ApplySettings("", s, &e));
    }
    REQUIRE(Eventually([&] { return t.right().roi.height == 300; }));
    REQUIRE(t.Streams(1));
    CHECK(Eventually([&] { return restarts >= 1; }));
    CHECK(restarts < 20);
}

TEST_CASE("stereo keeps sizes equal, offsets and exposure separate") {
    Rigged t(2);
    REQUIRE(Eventually([&] { return t.v().sync == "cable"; }));
    std::string e;
    CameraSettings s;
    s.width = 800; s.height = 600; s.offset_x = 160; s.exposure_us = 900;
    REQUIRE(t.m->ApplySettings("left", s, &e));
    REQUIRE(Eventually([&] { return t.left().roi.width == 800 && t.right().roi.width == 800; }));
    CHECK(t.left().roi.offset_x == 160);
    CHECK(t.right().roi.offset_x == 624);
    CHECK(t.left().exposure_us == 900);
    CHECK(t.right().exposure_us == 2000);
}

TEST_CASE("presets") {
    Rigged t(1);
    REQUIRE(t.Streams(1));
    std::string e;
    CameraSettings s;
    s.width = 512; s.offset_x = 64; s.exposure_us = 555.5;
    REQUIRE(t.m->ApplySettings("", s, &e));
    REQUIRE(Eventually([&] { return t.right().roi.width == 512; }));
    CHECK_FALSE(t.m->SavePreset("fast", &e));
    CHECK_FALSE(t.m->DeletePreset("full", &e));
    CHECK_FALSE(t.m->DeletePreset("nope", &e));
    for (const char* n : {"", " ", "a/b", "../x", "a\nb", "\xc3\xa9", "12345678901234567890123456789012345678901"}) {
        CHECK_FALSE(t.m->SavePreset(n, &e));
    }
    REQUIRE(t.m->SavePreset("Moon 1", &e));
    CHECK(Eventually([&] { return t.v().preset == "Moon 1" && t.v().presets.size() == 3; }));

    // A new process finds it again.
    t.m.reset();
    t.Start();
    REQUIRE(t.Streams(1));
    REQUIRE(t.m->ApplyPreset("Moon 1", &e));
    CHECK(Eventually([&] { return t.right().roi.width == 512 && t.right().roi.offset_x == 64 && t.right().exposure_us == 555.5; }));
    REQUIRE(t.m->DeletePreset("Moon 1", &e));
    CHECK(Eventually([&] { return t.v().preset.empty() && t.v().presets.size() == 2; }));
}

TEST_CASE("damaged preset files") {
    TempDir d;
    const std::string file = d.path + "/presets.yaml";
    const std::string good = "{width: 64, height: 64, exposure_us: 10}";
    std::string e;
    SECTION("garbage") {
        std::ofstream(file) << "presets: [[[ {";
        PresetStore p({}, d.path);
        CHECK(p.Names().empty());
        CHECK(fs::exists(file + ".bad"));
        CHECK(p.Save({"x", {}}, &e));
        CHECK(PresetStore({}, d.path).Names().size() == 1);
    }
    SECTION("one bad entry") {
        std::ofstream(file) << "presets:\n  - {name: ok, left: " << good << ", right: " << good << "}\n"
                            << "  - {name: nan, left: {width: 1, height: 1, exposure_us: .nan}, right: " << good << "}\n"
                            << "  - {name: ../evil, left: " << good << ", right: " << good << "}\n  - 7\n";
        PresetStore p({}, d.path);
        CHECK(p.Names() == std::vector<std::string>{"ok"});
    }
}

TEST_CASE("a slow subscriber only loses its own frames") {
    Rigged t(1, false);
    t.world->SetRateCap(200);
    t.Start();
    std::atomic<int> fast{0};
    auto quick = t.m->Subscribe("fast", [&](const FrameSet&) { ++fast; });
    auto slow = t.m->Subscribe("slow", [&](const FrameSet&) { std::this_thread::sleep_for(300ms); });
    REQUIRE(t.Streams(1));
    const auto before = t.right();
    const int fast_before = fast;
    std::this_thread::sleep_for(1500ms);
    const auto after = t.right();
    // Generous: the machine may be busy with a build.
    CHECK(after.frames - before.frames > 150);
    CHECK(fast - fast_before > 100);
    CHECK(slow->delivered() < 10);
    CHECK(slow->skipped() > 100);
    CHECK(after.dropped == before.dropped);  // nothing starved the driver
}

TEST_CASE("frames held by a subscriber stay valid while cameras come and go") {
    Rigged t(2);
    std::atomic<uint64_t> sum{0};
    auto sub = t.m->Subscribe("reader", [&](const FrameSet& f) {
        for (int i = 0; i < 5; ++i) {
            for (const Frame* p : {&f.left, &f.right}) {
                if (p->valid()) for (size_t k = 0; k < p->size; k += 4096) sum += p->data[k];
            }
            std::this_thread::sleep_for(5ms);
        }
    });
    for (int i = 0; i < 6; ++i) {
        const std::string serial = i % 2 ? "SIM-1" : "SIM-2";
        t.world->Unplug(serial);
        std::this_thread::sleep_for(120ms);
        t.world->Plug(serial);
        std::this_thread::sleep_for(120ms);
    }
    t.m.reset();
    CHECK(sum > 0);
    CHECK_FALSE(t.world->in_use("SIM-1"));
    CHECK_FALSE(t.world->in_use("SIM-2"));
}

TEST_CASE("browser video") {
    Rigged t(1, false);
    t.cfg.default_preset = "full";
    t.cfg.view_max_width = 512;
    t.cfg.view_fps = 15;
    t.Start();
    REQUIRE(t.Streams(1));
    Jpeg j;
    CHECK_FALSE(t.m->WaitNext("right", 0, 150, &j));  // nobody watching: not encoded
    for (int i = 0; i < 6; ++i) t.m->AddViewer("right");
    t.m->AddViewer("bogus");
    t.m->RemoveViewer("bogus");
    REQUIRE(t.m->WaitNext("right", 0, 3000, &j));
    const cv::Mat img = cv::imdecode(*j.data, cv::IMREAD_UNCHANGED);
    CHECK(img.cols == 512);
    CHECK(img.rows == 272);
    std::atomic<int> got{0};
    std::atomic<uint64_t> max_seq{0};
    std::vector<std::thread> viewers;
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < 6; ++i) {
        viewers.emplace_back([&] {
            Jpeg mine = j;
            const auto end = std::chrono::steady_clock::now() + 1s;
            while (std::chrono::steady_clock::now() < end) if (t.m->WaitNext("right", mine.seq, 200, &mine)) ++got;
            uint64_t seen = max_seq;
            while (mine.seq > seen && !max_seq.compare_exchange_weak(seen, mine.seq)) {}
        });
    }
    for (auto& v : viewers) v.join();
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    const uint64_t images = max_seq - j.seq;
    CHECK(images >= 5);
    CHECK(images <= 15 * seconds + 3);            // view_fps, not the camera's rate
    CHECK(got > static_cast<int>(images) * 3);    // shared by all six
    for (int i = 0; i < 6; ++i) t.m->RemoveViewer("right");
    t.m->RemoveViewer("right");                   // one too many does no harm
    CHECK_FALSE(t.m->WaitNext("right", 0, 200, &j));  // no stale image
    t.m->AddViewer("right");
    CHECK(t.m->WaitNext("right", 0, 3000, &j));
}

TEST_CASE("snapshots") {
    Rigged t(2);
    REQUIRE(Eventually([&] { return t.v().sync == "cable"; }));
    std::string e;
    REQUIRE(t.m->RequestSnapshot(&e));
    REQUIRE(Eventually([&] { return !t.v().last_snapshot.empty() && t.v().last_snapshot.find("right") != std::string::npos; }));
    int files = 0;
    std::string stamp;
    for (const auto& f : fs::directory_iterator(t.cfg.snapshot_dir)) {
        ++files;
        const std::string name = f.path().filename().string();
        CHECK(f.path().extension() == ".png");
        if (stamp.empty()) stamp = name.substr(0, 19);
        CHECK(name.substr(0, 19) == stamp);  // both halves of one pair
        const cv::Mat img = cv::imread(f.path().string(), cv::IMREAD_UNCHANGED);
        CHECK(img.cols == 640);
        CHECK(img.rows == 480);
        CHECK(img.type() == CV_8UC1);
        double lo, hi;
        cv::minMaxLoc(img, &lo, &hi);
        CHECK(hi > lo);
    }
    CHECK(files == 2);

    int accepted = 0;
    for (int i = 0; i < 20; ++i) accepted += t.m->RequestSnapshot(&e);
    CHECK(accepted < 20);
    CHECK_FALSE(e.empty());
    t.m->SetStreaming(false);
    CHECK_FALSE(t.m->RequestSnapshot(&e));
}

TEST_CASE("no snapshot when the disk is nearly full") {
    Rigged t(1, false);
    t.cfg.snapshot_min_free_mb = 2000000000;
    t.Start();
    REQUIRE(t.Streams(1));
    std::string e;
    CHECK_FALSE(t.m->RequestSnapshot(&e));
    CHECK(e.find("disk almost full") != std::string::npos);
    CHECK_FALSE(fs::exists(t.cfg.snapshot_dir));
}

TEST_CASE("loan and reclaim") {
    Rigged t(2);
    const bool on = GENERATE(true, false);
    REQUIRE(t.Mode("stereo"));
    t.m->SetStreaming(on);
    std::string e;
    REQUIRE(t.m->Release("my_test", &e));
    CHECK_FALSE(t.world->in_use("SIM-1"));
    CHECK_FALSE(t.world->in_use("SIM-2"));
    CHECK_FALSE(t.m->Release("other", &e));
    CHECK(e.find("my_test") != std::string::npos);
    CHECK(Eventually([&] { return t.v().loaned_to == "my_test" && t.v().mode == "none"; }));
    CHECK_FALSE(t.m->RequestSnapshot(&e));
    CHECK_FALSE(t.m->ApplyPreset("full", &e));
    {   // somebody else can really open them now
        CameraConfig c;
        c.serial = "SIM-1";
        SimCamera other(t.world, c);
        CHECK(other.Open());
        std::this_thread::sleep_for(150ms);
    }
    t.m->Reclaim();
    REQUIRE(t.Mode("stereo"));
    CHECK(t.v().loaned_to.empty());
    CHECK(t.v().want_streaming == on);
    if (on) CHECK(t.Streams(0));
    else CHECK(t.left().state == CameraState::Idle);
}

TEST_CASE("quick start and stop") {
    Rigged t(2);
    for (int i = 0; i < 50; ++i) {
        t.m->SetStreaming(i % 2);
        std::this_thread::sleep_for(std::chrono::milliseconds(i % 7 * 8));
    }
    t.m->SetStreaming(true);
    CHECK(t.Streams(0));
    CHECK(t.Streams(1));
    for (int i = 0; i < 10; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        t.m.reset();
        CHECK(std::chrono::steady_clock::now() - t0 < 2s);
        CHECK_FALSE(t.world->in_use("SIM-1"));
        t.Start();
        std::this_thread::sleep_for(std::chrono::milliseconds(i * 10));
    }
}

TEST_CASE("stopping a camera and a rig from their callbacks") {
    auto world = std::make_shared<SimWorld>(2);
    CameraConfig c;
    c.serial = "SIM-1";
    c.roi = {64, 64, -1, -1};
    {
        SimCamera cam(world, c);
        REQUIRE(cam.Open());
        REQUIRE(cam.Configure(c));
        for (int i = 0; i < 3; ++i) {
            REQUIRE(cam.Start([&](const Frame&) { cam.Stop(); }));
            REQUIRE(Eventually([&] { return !cam.IsGrabbing(); }));
        }
    }
    StereoConfig s;
    s.left = s.right = c;
    s.right.serial = "SIM-2";
    s.sync = StereoSync::FreeRun;
    StereoRig rig(std::make_shared<SimCamera>(world, s.left), std::make_shared<SimCamera>(world, s.right), s);
    REQUIRE(rig.Open());
    for (int i = 0; i < 3; ++i) {
        REQUIRE(rig.Start([&](const StereoFrame&) { rig.Stop(); }));
        REQUIRE(Eventually([&] { return !rig.IsRunning(); }));
    }
    rig.Close();
    // A start that fails half way leaves nothing running and names the culprit.
    REQUIRE(rig.Open());
    rig.left().Close();  // so its start fails, after the right one has started
    CHECK_FALSE(rig.Start([](const StereoFrame&) {}));
    CHECK(rig.failed_camera() == &rig.left());
    CHECK_FALSE(rig.IsRunning());
    CHECK_FALSE(rig.right().IsGrabbing());
}

TEST_CASE("cameras switched off in the config") {
    TempDir d;
    StateStore state;
    CamerasConfig cfg;
    cfg.driver = "none";
    cfg.snapshot_dir = d.path;
    CameraManager m(cfg, "", state);
    m.Start();
    CHECK_FALSE(state.Get().vision.enabled);
    CHECK(state.Get().vision.cameras.size() == 2);
    std::string e;
    CHECK_FALSE(m.ApplySettings("", {}, &e));
    CHECK_FALSE(m.RequestSnapshot(&e));
    CHECK(m.Release("x", &e));
    m.Reclaim();
    m.SetStreaming(true);
    m.NudgeRoi(1, 1);
}

TEST_CASE("each picture of the live view says when and where it was taken") {
    Rigged t(1, false);
    t.m = std::make_unique<CameraManager>(t.cfg, t.dir.path + "/state", t.state, std::make_unique<SimDriver>(t.world), t.timing);
    t.m->SetVideoNote([](const std::string& camera, const Frame& f) {
        return camera + stream::FrameNote(f, Pose{0.25, -0.125, 0, 0}, stream::TargetBox{1000, 500.5, 40, 30});
    });
    t.m->Start();
    t.m->AddViewer("right");
    Jpeg j;
    REQUIRE(t.m->WaitNext("right", 0, 5000, &j));
    CHECK(j.note.find("right{\"t\":") == 0);
    CHECK(j.note.find(R"(,"roi":[704,304,640,480],"pose":[0.250000,-0.125000],"box":[1000.0,500.5,40.0,30.0]})") != std::string::npos);
    CHECK(stream::FrameNote({}, std::nullopt, std::nullopt) == R"({"t":0.0,"roi":[0,0,0,0]})");
    CHECK(stream::FrameNote({}, Pose{std::nan(""), 0, 0, 0}, std::nullopt) == R"({"t":0.0,"roi":[0,0,0,0]})");
}
