// The calibration file and the service around it.
#include "calib_sim.h"
#include "turret/calib/calibration_service.h"
#include "turret/core/log.h"

#include <unistd.h>

#include <atomic>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <filesystem>
#include <fstream>
#include <functional>
#include <sstream>
#include <thread>

using namespace turret;
using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
namespace fs = std::filesystem;

namespace {

struct TempDir {
    fs::path path;
    TempDir() {
        std::string t = (fs::temp_directory_path() / "turret-calib-XXXXXX").string();
        path = mkdtemp(t.data());
    }
    ~TempDir() { fs::remove_all(path); }
    std::string File(const std::string& name) const { return (path / name).string(); }
};

void Write(const std::string& path, const std::string& text) { std::ofstream(path) << text; }
std::string Read(const std::string& path) {
    std::stringstream s;
    s << std::ifstream(path).rdbuf();
    return s.str();
}

bool Wait(const std::function<bool()>& done, int ms = 20000) {
    for (int i = 0; i < ms / 10; ++i) {
        if (done()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return done();
}

VisionStatus Vision(const std::string& serial, int roi_width = 640, int roi_height = 480) {
    VisionStatus v;
    v.cameras.resize(2);
    v.cameras[0].name = "left";
    CameraStatus& c = v.cameras[1];
    c.name = "right";
    if (serial.empty()) return v;
    c.serial = serial;
    c.state = CameraState::Streaming;
    c.sensor_width = 2048;
    c.sensor_height = 1088;
    c.roi = {roi_width, roi_height, (2048 - roi_width) / 2, (1088 - roi_height) / 2};
    return v;
}

MotionStatus Motors() {
    MotionStatus m;
    m.state = MotionState::Armed;
    return m;
}

CamerasConfig Cams(const TempDir& dir, double lens_mm = 0) {
    CamerasConfig c;
    c.calibration_dir = dir.File("calibration");
    c.lens_mm = lens_mm;
    return c;
}

std::vector<std::string> Problems(const std::string& path, StoredCalibration* c) {
    std::vector<std::string> p;
    *c = LoadCalibration(path, &p);
    return p;
}

const char* const kBoardFile = R"(serial: "123"
sensor: {width: 2048, height: 1088}
lens: {fx: 1467, fy: 1466, cx: 1032, cy: 537, distortion: [-0.12, 0.05, 0.0003, -0.0002], error_px: 0.2}
)";

}  // namespace

TEST_CASE("file: everything survives saving and loading") {
    TempDir dir;
    StoredCalibration c, back;
    c.serial = "21720592";
    c.width = 2048;
    c.height = 1088;
    c.lens = LensCalibration{1467.25, 1466.5, 1031.5, 537.25, {-0.12, 0.05, 0.0003, -0.0002, 0.001}, "motion", 0.21, "2026-12-26"};
    c.mount = MountCalibration{-1.2, 1.5, 1.3, "2026-12-25"};
    c.crosshair = Pixel{1040.5, 512.25};
    const std::string path = CalibrationPath(dir.File("new/folder"), c.serial);
    std::string error;
    REQUIRE(SaveCalibration(path, c, &error));
    CHECK(Problems(path, &back).empty());
    CHECK(back.serial == c.serial);
    CHECK(back.width == 2048);
    REQUIRE(back.lens);
    CHECK(back.lens->fy == 1466.5);
    CHECK(back.lens->cx == 1031.5);
    CHECK(back.lens->distortion == c.lens->distortion);
    CHECK(back.lens->source == "motion");
    CHECK(back.lens->error_px == 0.21);
    CHECK(back.lens->date == "2026-12-26");
    REQUIRE(back.mount);
    CHECK(back.mount->roll == 1.3);
    CHECK(back.mount->date == "2026-12-25");
    REQUIRE(back.crosshair);
    CHECK(back.crosshair->y == 512.25);
    CHECK_FALSE(fs::exists(path + ".tmp"));
    CHECK_FALSE(fs::exists(path + ".bad"));

    CHECK_FALSE(SaveCalibration("/proc/nowhere/x.yaml", c, &error));
    CHECK_THAT(error, ContainsSubstring("/proc/nowhere/x.yaml"));
    // A serial number can't lead out of the folder.
    CHECK(CalibrationPath("/a", "../../etc/x") == "/a/______etc_x.yaml");
}

TEST_CASE("file: written by hand, only the focal length") {
    TempDir dir;
    const std::string path = dir.File("a.yaml");
    Write(path, "lens:\n  fx: 1500\n");
    StoredCalibration c;
    REQUIRE(Problems(path, &c).empty());
    std::vector<std::string> p;
    const CameraModel m = ApplyCalibration(CameraModel::FromLens(2048, 1088, 8, 5.5), c, &p);
    CHECK(p.empty());
    CHECK(m.fx == 1500);
    CHECK(m.fy == 1500);
    CHECK(m.cx == 1023.5);
    CHECK(m.distortion == std::array<double, 5>{});
    CHECK(m.source == "board");
    CHECK_FALSE(m.mount_known);
    CHECK(Problems(dir.File("missing.yaml"), &c).empty());
}

TEST_CASE("file: a mistake is explained and costs only its own part") {
    TempDir dir;
    const std::string path = dir.File("a.yaml");
    const auto load = [&](const std::string& lens) {
        Write(path, lens + "\ncrosshair: {x: 1000, y: 500}\n");
        StoredCalibration c;
        const std::vector<std::string> problems = Problems(path, &c);
        CHECK(c.crosshair.has_value());
        CHECK_FALSE(c.lens.has_value());
        REQUIRE(problems.size() == 1);
        return problems[0];
    };
    CHECK_THAT(load("lens: {fy: 1500}"), ContainsSubstring("fx is missing"));
    CHECK_THAT(load("lens: {fx: 8mm}"), ContainsSubstring("fx is not a number"));
    CHECK_THAT(load("lens: {fx: 8}"), ContainsSubstring("must be between 50"));
    CHECK_THAT(load("lens: {fx: .nan}"), ContainsSubstring("must be between"));
    CHECK_THAT(load("lens: {fx: 1500, distortion: [0, 0, 0, 0, 0, 0, 0, 0]}"), ContainsSubstring("up to 5"));
    CHECK_THAT(load("lens: 1500"), ContainsSubstring("lens must be"));

    StoredCalibration c;
    Write(path, "lens: {fx: 1500, focus: 3}\n");
    CHECK(Problems(path, &c).size() == 1);   // unknown key: said, but used
    CHECK(c.lens);
    for (const char* junk : {"{{{", "- 1\n- 2\n", "\xff\xfe\x01", "", "just text", "lens: [", "crosshair: {x: 1}", "sensor: 5"}) {
        Write(path, junk);
        INFO(junk);
        CHECK_FALSE(Problems(path, &c).empty());
        CHECK_FALSE(c.lens);
        CHECK_FALSE(c.crosshair);
    }
    Write(path, std::string(1 << 20, '['));
    CHECK(Problems(path, &c).size() == 1);

    // Numbers that are fine one by one, but not together with this camera.
    std::vector<std::string> p;
    const CameraModel start = CameraModel::FromLens(2048, 1088, 8, 5.5);
    Write(path, "lens: {fx: 1467, distortion: [-0.12, 0.05, 0, 0, -9]}\n");
    CHECK(Problems(path, &c).empty());
    CHECK(ApplyCalibration(start, c, &p).fx == start.fx);
    REQUIRE(p.size() == 1);
    CHECK_THAT(p[0], ContainsSubstring("k1, k2, p1, p2, k3"));
    p.clear();
    Write(path, "sensor: {width: 1024, height: 544}\nlens: {fx: 700}\nmount: {roll: 2}\n");
    CHECK(Problems(path, &c).empty());
    const CameraModel m = ApplyCalibration(start, c, &p);
    CHECK(m.fx == start.fx);
    CHECK(m.mount_roll == 2);
    REQUIRE(p.size() == 1);
    CHECK_THAT(p[0], ContainsSubstring("1024x544"));
}

TEST_CASE("service: guess, lens, then the file of whichever camera is there") {
    TempDir dir;
    StateStore state;
    {
        CalibrationService s(Cams(dir), state);
        CHECK(s.ModelFor("right").source == "guess");
        CHECK(s.ModelFor("right").fx == Approx(8000 / 5.5));
    }
    fs::create_directories(dir.File("calibration"));
    Write(dir.File("calibration/123.yaml"), kBoardFile);
    CalibrationService s(Cams(dir, 8), state);
    CHECK(s.ModelFor("right").source == "lens");
    state.SetVision(Vision("123"));
    REQUIRE(Wait([&] { return s.ModelFor("right").source == "board"; }));
    CHECK(s.ModelFor("right").fy == 1466);
    CHECK(s.ModelFor("left").source == "lens");
    CHECK(state.Get().calibration.cameras.at(1).source == "board");
    CHECK(state.Get().calibration.cameras.at(1).error_px == 0.2);
    // Unplugged: still the same. Another one: not the same.
    state.SetVision(Vision(""));
    std::this_thread::sleep_for(std::chrono::milliseconds(700));
    CHECK(s.ModelFor("right").source == "board");
    state.SetVision(Vision("456"));
    REQUIRE(Wait([&] { return s.ModelFor("right").source == "lens"; }));
    // Written while the service runs, and deleted again.
    Write(dir.File("calibration/456.yaml"), "lens: {fx: 1500}\n");
    REQUIRE(Wait([&] { return s.ModelFor("right").fx == 1500; }));
    fs::remove(dir.File("calibration/456.yaml"));
    REQUIRE(Wait([&] { return s.ModelFor("right").source == "lens"; }));
}

TEST_CASE("service: a configured serial number is loaded before the camera is there") {
    TempDir dir;
    fs::create_directories(dir.File("calibration"));
    Write(dir.File("calibration/123.yaml"), kBoardFile);
    StateStore state;
    CamerasConfig c = Cams(dir);
    c.right_serial = "123";
    CHECK(CalibrationService(c, state).ModelFor("right").source == "board");
}

TEST_CASE("service: a file for another camera or with mistakes doesn't stop it") {
    TempDir dir;
    fs::create_directories(dir.File("calibration"));
    const std::string path = dir.File("calibration/123.yaml");
    CamerasConfig config = Cams(dir, 8);
    config.right_serial = "123";
    StateStore state;
    Write(path, "serial: \"999\"\nlens: {fx: 1500}\n");
    std::string error;
    {
        CalibrationService s(config, state);
        CHECK(s.ModelFor("right").source == "lens");
        CHECK(s.SetCrosshair("right", 1000, 500, &error));
    }
    CHECK_THAT(Read(path), ContainsSubstring("999"));   // not ours to change
    Write(path, "lens: {fx: oops}\n");
    const uint64_t before = RecentLogs().empty() ? 0 : RecentLogs().back().seq;
    CalibrationService s(config, state);
    CHECK(s.ModelFor("right").source == "lens");
    bool told = false;
    for (const LogEntry& e : RecentLogs(before)) told |= e.text.find("fx is not a number") != std::string::npos;
    CHECK(told);
    // Saving something new keeps what the user wrote.
    REQUIRE(s.SetCrosshair("right", 1000, 500, &error));
    REQUIRE(Wait([&] { return fs::exists(path + ".bad"); }));
    CHECK_THAT(Read(path + ".bad"), ContainsSubstring("oops"));
}

TEST_CASE("service: the crosshair counts at once, is saved, and leaves the lens alone") {
    TempDir dir;
    fs::create_directories(dir.File("calibration"));
    const std::string path = dir.File("calibration/123.yaml");
    Write(path, kBoardFile);
    StateStore state;
    std::string error;
    {
        CalibrationService s(Cams(dir), state);
        CHECK_FALSE(s.SetCrosshair("right", 1000, 500, &error));   // which camera?
        state.SetVision(Vision("123"));
        REQUIRE(s.SetCrosshair("right", 1050, 480, &error));   // right after it was plugged in
        REQUIRE(Wait([&] { return s.ModelFor("right").source == "board"; }));
        CHECK(s.ModelFor("right").crosshair.x == 1050);
        CHECK_FALSE(s.SetCrosshair("middle", 1000, 500, &error));
        for (const Pixel bad : {Pixel{-1, 500}, Pixel{2048, 500}, Pixel{1000, 1088}, Pixel{std::nan(""), 500}})
            CHECK_FALSE(s.SetCrosshair("right", bad.x, bad.y, &error));
        CHECK_THAT(error, ContainsSubstring("inside the picture"));
        REQUIRE(s.SetCrosshair("right", 1100, 480, &error));
        CHECK(s.ModelFor("right").crosshair.x == 1100);
        CHECK(state.Get().calibration.cameras.at(1).crosshair_x == 1100);
    }   // stopping right away must not lose it
    StoredCalibration c;
    CHECK(Problems(path, &c).empty());
    REQUIRE(c.crosshair);
    CHECK(c.crosshair->x == 1100);
    REQUIRE(c.lens);
    CHECK(c.lens->fx == 1467);
    CHECK(c.lens->error_px == 0.2);
    CHECK(CalibrationService(Cams(dir), state).ModelFor("right").crosshair.y == 480);
}

TEST_CASE("service: a crosshair alone doesn't freeze the guessed lens") {
    TempDir dir;
    StateStore state;
    state.SetVision(Vision("123"));
    std::string error;
    REQUIRE(CalibrationService(Cams(dir), state).SetCrosshair("right", 1100, 480, &error));
    CalibrationService s(Cams(dir, 12), state);
    CHECK(s.ModelFor("right").source == "lens");
    CHECK(s.ModelFor("right").fx == Approx(12000 / 5.5));
    CHECK(s.ModelFor("right").crosshair.x == 1100);
}

TEST_CASE("service: without a folder, or one that can't be written, it works from memory") {
    TempDir dir;
    StateStore state;
    state.SetVision(Vision("123"));
    CamerasConfig c;
    for (const std::string& folder : {std::string(), std::string("/proc/nowhere")}) {
        c.calibration_dir = folder;
        CalibrationService s(c, state);
        std::string error;
        REQUIRE(s.SetCrosshair("right", 1100, 480, &error));
        std::this_thread::sleep_for(std::chrono::milliseconds(700));
        CHECK(s.ModelFor("right").crosshair.x == 1100);
    }
}

namespace {

// Shows the service what the tracker would while the gimbal goes through the poses.
void Show(CalibrationService& s, const std::vector<MotionSample>& looks, double speed = 0.02, double confidence = 0.9) {
    for (MotionSample l : looks) {
        l.gimbal.yaw_vel = speed;
        s.Observe({"right", l.gimbal, l.pixel, confidence});
    }
}

}  // namespace

TEST_CASE("service: calibration by motion from start to file") {
    TempDir dir;
    StateStore state;
    state.SetVision(Vision("123"));
    state.SetMotion(Motors());
    const CameraModel truth = TrueCamera();
    const std::vector<MotionSample> looks = Looks(truth, {0.05, 0.05});
    std::string error;
    const auto status = [&] { return state.Get().calibration; };
    const auto says = [&](const std::string& text) {
        return Wait([&] { return status().message.find(text) != std::string::npos; });
    };
    {
        CalibrationService s(Cams(dir, 8), state);
        CHECK_FALSE(s.FinishMotion(&error));
        REQUIRE(s.SetCrosshair("right", 1060, 520, &error));
        REQUIRE(s.StartMotion("right", &error));
        CHECK_FALSE(s.StartMotion("right", &error));
        CHECK(status().running == "right");
        CHECK(says("click a still object"));

        // What is no use is not collected, and the operator is told why.
        // Again and again: it is only said for 2 s, and a busy disk can take longer.
        CHECK(Wait([&] {
            Show(s, looks, 0.4);
            return status().message.find("too fast") != std::string::npos;
        }));
        Show(s, looks, 0.02, 0.2);
        CHECK(says("not sure of this object"));
        s.Observe({"left", {}, {1000, 500}, 1});
        s.Observe({"right", {std::nan(""), 0, 0, 0}, {1000, 500}, 1});
        CHECK(status().samples == 0);

        // The same spot over and over is one look.
        for (int i = 0; i < 200; ++i) Show(s, {looks[31]});
        CHECK(says("of 9 parts seen"));
        CHECK(status().samples == 1);
        CHECK_FALSE(s.FinishMotion(&error));
        CHECK_THAT(error, ContainsSubstring("not enough yet: move further"));

        // All but the middle right: from the upper left, the gimbal has to go
        // left to bring the object there.
        std::vector<MotionSample> most;
        for (const MotionSample& l : looks) if (l.pixel.x < 1130 || std::abs(l.pixel.y - 543) > 85) most.push_back(l);
        Show(s, most);
        Show(s, {looks[0]});
        CHECK(says("move further left"));
        CHECK(says("middle right part"));

        Show(s, looks);
        CHECK(says("enough: finish now"));
        CHECK(says("full sensor preset"));
        CHECK(status().samples > 50);
        CHECK(status().yaw_range > 0.05);
        CHECK(status().pitch_range > 0.03);
        REQUIRE(s.FinishMotion(&error));
        REQUIRE(Wait([&] { return status().running.empty(); }));
        INFO(status().message);
        CHECK_THAT(status().message, ContainsSubstring("calibrated: focal length"));
        const CameraModel m = s.ModelFor("right");
        CHECK(m.source == "motion");
        CHECK(m.mount_known);
        CHECK(m.crosshair.x == 1060);
        CHECK(WorstMiss(truth, m, 290, 210) < 8);
        CHECK(status().cameras.at(1).mount_known);
    }
    StateStore other;
    other.SetVision(Vision("123"));
    CalibrationService again(Cams(dir), other);
    CHECK(again.ModelFor("right").source == "motion");
    CHECK(again.ModelFor("right").crosshair.x == 1060);
    CHECK(WorstMiss(truth, again.ModelFor("right"), 290, 210) < 8);
}

TEST_CASE("service: when motion calibration can't start, or ends early") {
    TempDir dir;
    StateStore state;
    state.SetVision(Vision(""));
    state.SetMotion(Motors());
    CalibrationService s(Cams(dir, 8), state);
    std::string error;
    CHECK_FALSE(s.StartMotion("right", &error));
    CHECK_THAT(error, ContainsSubstring("camera is not running"));
    CHECK_FALSE(s.StartMotion("up", &error));
    state.SetVision(Vision("123"));
    MotionStatus m = Motors();
    m.confirm_position = "the motors were turned by hand";
    state.SetMotion(m);
    CHECK_FALSE(s.StartMotion("right", &error));
    CHECK_THAT(error, ContainsSubstring("confirm the position"));

    const auto ended = [&] { return Wait([&] { return state.Get().calibration.running.empty(); }); };
    state.SetMotion(Motors());
    REQUIRE(s.StartMotion("right", &error));
    s.CancelMotion();
    CHECK(state.Get().calibration.running.empty());
    CHECK_THAT(state.Get().calibration.message, ContainsSubstring("cancelled"));

    // Lost power: the readings before and after don't belong together.
    REQUIRE(s.StartMotion("right", &error));
    state.SetMotion(m);
    REQUIRE(ended());
    CHECK_THAT(state.Get().calibration.message, ContainsSubstring("position of the gimbal was lost"));

    state.SetMotion(Motors());
    REQUIRE(s.StartMotion("right", &error));
    state.SetVision(Vision("456"));
    REQUIRE(ended());
    CHECK_THAT(state.Get().calibration.message, ContainsSubstring("disconnected"));

    // A bad result changes nothing.
    state.SetVision(Vision("123"));
    REQUIRE(Wait([&] { return s.ModelFor("right").source == "lens"; }));
    std::vector<MotionSample> looks = Looks(TrueCamera(), {0.05, 0.05});
    for (MotionSample& l : looks) l.gimbal.yaw = -l.gimbal.yaw;
    REQUIRE(s.StartMotion("right", &error));
    Show(s, looks);
    REQUIRE(s.FinishMotion(&error));
    REQUIRE(ended());
    CHECK_THAT(state.Get().calibration.message, ContainsSubstring("failed, nothing changed"));
    CHECK(s.ModelFor("right").source == "lens");
    CHECK_FALSE(fs::exists(dir.File("calibration/123.yaml")));
}

TEST_CASE("service: used from many threads, callers never wait for the calculation") {
    TempDir dir;
    StateStore state;
    state.SetVision(Vision("123", 2048, 1088));
    state.SetMotion(Motors());
    CalibrationService s(Cams(dir, 8), state);
    LookOptions o;
    o.half_width = 930;
    o.half_height = 480;
    o.columns = 24;
    o.rows = 12;
    const std::vector<MotionSample> looks = Looks(TrueCamera(), {0, 0.03}, o);
    std::atomic<bool> stop{false}, broken{false};
    std::atomic<int64_t> worst_us{0};
    const auto timed = [&](const auto& call) {
        const auto t = std::chrono::steady_clock::now();
        call();
        const int64_t us = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - t).count();
        for (int64_t w = worst_us; us > w && !worst_us.compare_exchange_weak(w, us);) {}
    };
    const auto rest = [] { std::this_thread::sleep_for(std::chrono::microseconds(100)); };
    std::vector<std::thread> threads;
    struct Joiner {   // also when a REQUIRE fails
        std::vector<std::thread>& threads;
        std::atomic<bool>& stop;
        ~Joiner() {
            stop = true;
            for (std::thread& t : threads) if (t.joinable()) t.join();
        }
    } joiner{threads, stop};
    threads.emplace_back([&] {
        while (!stop) timed([&] {
            const CameraModel m = s.ModelFor("right");
            // Never half of one model and half of another.
            if (m.source == "motion" ? !m.mount_known || m.distortion[0] == 0 : m.mount_known) broken = true;
        }), rest();
    });
    threads.emplace_back([&] { while (!stop) for (const MotionSample& l : looks) timed([&] { s.Observe({"right", l.gimbal, l.pixel, 1}); }), rest(); });
    threads.emplace_back([&] {
        std::string e;
        for (int i = 0; !stop; ++i) {
            timed([&] { s.SetCrosshair("right", 1000 + i % 50, 500, &e); });
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    });
    std::string error;
    int finished = 0;
    for (int i = 0; i < 4; ++i) {
        REQUIRE(s.StartMotion("right", &error));
        REQUIRE(Wait([&] { return s.FinishMotion(&error); }));
        if (i == 1) s.CancelMotion();
        REQUIRE(Wait([&] { return state.Get().calibration.running.empty(); }));
        finished += state.Get().calibration.message.find("calibrated: ") == 0;
    }
    stop = true;
    for (std::thread& t : threads) t.join();
    CHECK(finished == 3);
    CHECK_FALSE(broken);
    CHECK(worst_us < 100000);   // a busy Pi may pause a thread; the fit takes longer than that
    std::string last;
    REQUIRE(s.SetCrosshair("right", 777, 333, &last));
    REQUIRE(Wait([&] {
        StoredCalibration c;
        Problems(dir.File("calibration/123.yaml"), &c);
        return c.crosshair && c.crosshair->x == 777 && c.lens && c.lens->source == "motion" && c.mount;
    }));
}

TEST_CASE("turning a calibration describes the same view") {
    CameraModel start = CameraModel::FromLens(2048, 1088, 8, 5.5);
    StoredCalibration c;
    c.lens = LensCalibration{1467, 1466, 1032, 537, {-0.12, 0.05, 0.0013, -0.0012, 0.001}, "board", 0.2, ""};
    c.mount = MountCalibration{-1.2, 1.5, 1.3, ""};
    c.crosshair = Pixel{1100, 500};
    std::vector<std::string> problems;
    const CameraModel before = ApplyCalibration(start, c, &problems);
    TurnCalibration(&c, 2048, 1088);
    const CameraModel after = ApplyCalibration(start, c, &problems);
    CHECK(problems.empty());
    CHECK(c.upside_down);
    CHECK(std::abs(c.mount->roll) > 178);
    for (const Pixel p : {Pixel{100, 80}, Pixel{1900, 300}, Pixel{700, 1000}, before.crosshair}) {
        const Vec3 a = before.PixelToHead(p), b = after.PixelToHead({2047 - p.x, 1087 - p.y});
        for (int i = 0; i < 3; ++i) CHECK(a[i] == Approx(b[i]).margin(1e-9));
    }
    CHECK(after.crosshair.x == 947);
    TurnCalibration(&c, 2048, 1088);
    CHECK_FALSE(c.upside_down);
    CHECK(c.mount->roll == Approx(1.3));
    CHECK(c.lens->distortion[2] == 0.0013);
}

TEST_CASE("service: the calibration follows when the camera is turned") {
    TempDir dir;
    StateStore state;
    const CamerasConfig cfg = Cams(dir);
    const std::string path = CalibrationPath(cfg.calibration_dir, "123");
    fs::create_directories(cfg.calibration_dir);
    Write(path, std::string(kBoardFile) + "crosshair: {x: 1100, y: 500}\n");
    VisionStatus v = Vision("123");
    state.SetVision(v);
    state.SetMotion(Motors());
    {
        CalibrationService s(cfg, state);
        CHECK(s.ModelFor("right").crosshair.x == 1100);
        std::string error;
        REQUIRE(s.StartMotion("right", &error));
        v.cameras[1].upside_down = true;
        state.SetVision(v);
        REQUIRE(Wait([&] { return s.ModelFor("right").crosshair.x == 947; }));
        CHECK(s.ModelFor("right").cx == 2047 - 1032);
        CHECK(Wait([&] { return state.Get().calibration.running.empty(); }));
        REQUIRE(s.SetCrosshair("right", 900, 600, &error));
        CHECK(Wait([&] { return Read(path).find("900.00") != std::string::npos; }));
        CHECK_THAT(Read(path), ContainsSubstring("upside_down: true"));
    }
    {
        CalibrationService s(cfg, state);   // already turned
        CHECK(s.ModelFor("right").crosshair.x == 900);
        CHECK(s.ModelFor("right").cx == 2047 - 1032);
    }
    // Nothing known yet: the file still says how the pictures are turned.
    fs::remove(path);
    CalibrationService s(cfg, state);
    CHECK_THAT(Read(path), ContainsSubstring("upside_down: true"));
    CHECK(s.ModelFor("right").crosshair.x == 1023.5);
}
