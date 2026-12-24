// Turret gimbal: PS4 teleop of yaw/pitch (moteus r4.11 via pi3hat),
// PWM main camera, and Basler cameras (stereo, or mono while only one is fitted).
//
// Controls
//   Left stick  Y       pitch velocity (up / down)
//   Right stick X       yaw velocity   (left / right)
//   L1 (hold)           fine (slow) mode
//   Cross (X)           arm motors        Circle (O)   disarm motors
//   Triangle            go home (0, 0)    Options      quit
//   L2                  main camera PWM (only while armed)
//   Square              start/stop Basler camera stream
//   D-pad               nudge camera ROI (live)
//   R1                  snapshot (full-resolution PNG in snapshots/)
//
// Browser view: http://<pi-address>:8080/  (live camera view, status, snapshot)
//
// Run with sudo (pi3hat + pigpio need /dev/mem). Flags: --no-cameras (alias --no-stereo), --no-web
//
// Structure: everything is set up in main(), then a fixed-rate loop reads the
// controller, turns sticks into velocities (teleop.h), and calls
// Gimbal::Update(). Controller callbacks only set request flags; the loop is
// the single owner of the gimbal and cameras. See docs/architecture.md.

#include <pigpio.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>

#include "camera/vision.h"
#include "stream/snapshot_writer.h"
#include "stream/web_view.h"
#include "constants.h"
#include "gimbal.h"
#include "main_camera.h"
#include "ps4_controller.h"
#include "teleop.h"

namespace {

std::atomic<bool> g_running{true};

void HandleSignal(int) { g_running = false; }

const char* ModeName(mjbots::moteus::Mode m) {
    using M = mjbots::moteus::Mode;
    switch (m) {
        case M::kStopped: return "stop";
        case M::kFault: return "FAULT";
        case M::kPosition: return "pos";
        case M::kPositionTimeout: return "TIMEOUT";
        case M::kZeroVelocity: return "zvel";
        case M::kBrake: return "brake";
        default: return "other";
    }
}

turret::camera::StereoConfig MakeStereoConfig() {
    namespace S = Constants::Stereo;
    turret::camera::StereoConfig c;
    c.sync = turret::camera::StereoSync::MasterSlave;

    c.left.name = "left";
    c.left.serial = S::LEFT_SERIAL;
    c.left.pixel_format = S::PIXEL_FORMAT;
    c.left.roi = {S::ROI_WIDTH, S::ROI_HEIGHT, -1, -1};
    c.left.exposure_us = S::EXPOSURE_US;
    c.left.frame_rate_hz = 0.0;  // max for this ROI

    c.right = c.left;
    c.right.name = "right";
    c.right.serial = S::RIGHT_SERIAL;
    return c;
}

}  // namespace

int main(int argc, char** argv) {
    using namespace std::chrono_literals;
    namespace G = Constants::Gimbal;

    bool want_cameras = true;
    bool want_web = true;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--no-cameras") == 0 ||
            std::strcmp(argv[i], "--no-stereo") == 0) {
            want_cameras = false;
        } else if (std::strcmp(argv[i], "--no-web") == 0) {
            want_web = false;
        }
    }

    // --- GPIO / main camera -------------------------------------------
    // We handle signals ourselves so the motors are always stopped cleanly.
    gpioCfgSetInternals(gpioCfgGetInternals() | PI_CFG_NOSIGHANDLER);
    if (gpioInitialise() < 0) {
        std::cerr << "pigpio initialization failed (run with sudo, and make sure pigpiod is not running)\n";
        return 1;
    }
    std::signal(SIGINT, HandleSignal);
    std::signal(SIGTERM, HandleSignal);

    turret::MainCamera main_camera;
    main_camera.Initialize();

    // --- Controller ---------------------------------------------------
    // Deadzone is handled (with rescaling) in teleop.h, so none here.
    PS4Controller controller(0.0f);
    if (!controller.openDevice()) {
        gpioTerminate();
        return 1;
    }

    // --- Gimbal -------------------------------------------------------
    std::unique_ptr<turret::Gimbal> gimbal;
    try {
        gimbal = std::make_unique<turret::Gimbal>(turret::GimbalConfig::FromConstants());
    } catch (const std::exception& e) {
        std::cerr << "[Gimbal] pi3hat init failed: " << e.what() << "\n";
        gpioTerminate();
        return 1;
    }
    if (!gimbal->Initialize()) {
        gpioTerminate();
        return 1;
    }

    // --- Browser view + snapshots ---------------------------------------
    // Declared before `vision` so they outlive the camera threads using them.
    namespace S = Constants::Stream;
    turret::stream::WebView web({S::WEB_PORT, S::VIEW_MAX_FPS, S::VIEW_MAX_WIDTH, S::JPEG_QUALITY});
    if (want_web) web.Start();
    turret::stream::SnapshotWriter snapshots(S::SNAPSHOT_DIR);
    std::atomic<bool> snapshot_pending{false};

    // --- Basler cameras (optional) ------------------------------------
    // Vision picks stereo or mono depending on which cameras are plugged in.
    std::unique_ptr<turret::camera::Vision> vision;
    if (want_cameras) vision = turret::camera::Vision::Open(MakeStereoConfig());

    // Snapshot request (controller R1 or the web page). The next frame (or
    // stereo pair) to arrive is saved by the hooks below. Thread-safe.
    auto request_snapshot = [&]() -> std::string {
        if (!vision) return "no camera connected";
        if (!vision->IsRunning()) return "camera is not streaming (press Square)";
        snapshot_pending = true;
        return std::string("snapshot requested -> ") + S::SNAPSHOT_DIR;
    };
    web.OnSnapshotRequest(request_snapshot);

    // Frame hooks. Both run on a camera grab thread: keep them fast or hand
    // frames to a worker. Driver buffers are held while a Frame lives.
    auto on_stereo = [&](const turret::camera::StereoFrame& pair) {
        web.Publish(pair.left);
        web.Publish(pair.right);
        if (snapshot_pending.exchange(false)) snapshots.Save({pair.left, pair.right});
        // Stereo processing (disparity, moon detection, ...) goes here.
    };
    auto on_mono = [&](turret::camera::CameraRole /*role*/, const turret::camera::Frame& frame) {
        web.Publish(frame);
        if (snapshot_pending.exchange(false)) snapshots.Save({frame});
        // Single-camera processing (moon detection, ...) goes here.
    };

    // --- Controller bindings ------------------------------------------
    // Callbacks run on the controller thread: only set flags here, the
    // control loop owns the gimbal and cameras.
    std::atomic<bool> req_arm{false}, req_disarm{false}, req_home{false};
    std::atomic<bool> req_camera_toggle{false};
    std::atomic<int> req_roi_dx{0}, req_roi_dy{0};

    controller.cross.pressed([&] { req_arm = true; });
    controller.circle.pressed([&] { req_disarm = true; });
    controller.triangle.pressed([&] { req_home = true; });
    controller.options.pressed([&] { g_running = false; });
    controller.square.pressed([&] { req_camera_toggle = true; });
    controller.r1.pressed([&] { std::cout << "\n[Snapshot] " << request_snapshot() << "\n"; });
    constexpr int kRoiStep = 32;
    controller.dpad_left.pressed([&] { req_roi_dx -= kRoiStep; });
    controller.dpad_right.pressed([&] { req_roi_dx += kRoiStep; });
    controller.dpad_up.pressed([&] { req_roi_dy -= kRoiStep; });
    controller.dpad_down.pressed([&] { req_roi_dy += kRoiStep; });
    controller.disconnected([&] {
        std::cerr << "\n[PS4Controller] disconnected - stopping\n";
        g_running = false;
    });
    controller.start();

    if (vision && S::AUTOSTART_CAMERA) vision->Start(on_stereo, on_mono);

    std::cout << "Ready. Cross = arm, Circle = disarm, Triangle = home, Options = quit.\n";

    // --- Control loop -------------------------------------------------
    const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / G::CONTROL_RATE_HZ));
    const turret::StickProfile yaw_profile = turret::YawStickProfile();
    const turret::StickProfile pitch_profile = turret::PitchStickProfile();
    auto next = std::chrono::steady_clock::now();
    int print_counter = 0;
    std::string last_fault;

    while (g_running) {
        if (req_disarm.exchange(false)) gimbal->Disarm();
        if (req_arm.exchange(false)) gimbal->Arm();
        if (req_home.exchange(false)) gimbal->Home();

        if (req_camera_toggle.exchange(false) && vision) {
            if (vision->IsRunning()) vision->Stop();
            else vision->Start(on_stereo, on_mono);
        }
        const int dx = req_roi_dx.exchange(0), dy = req_roi_dy.exchange(0);
        if ((dx || dy) && vision) {
            const auto roi = vision->roi();  // actual offsets, set at Configure
            vision->MoveRoi(std::max(0, roi.offset_x + dx), std::max(0, roi.offset_y + dy));
        }

        // Sticks -> velocity (rev/s). Left stick: pitch only. Right: yaw only.
        const double scale = controller.l1.value ? Constants::Teleop::FINE_SCALE : 1.0;
        const double yaw_vel =
            turret::StickToVelocity(controller.right_stick_x.value, yaw_profile, scale);
        const double pitch_vel =
            turret::StickToVelocity(controller.left_stick_y.value, pitch_profile, scale);
        gimbal->SetVelocity(yaw_vel, pitch_vel);

        try {
            gimbal->Update();
        } catch (const std::exception& e) {
            std::cerr << "\n[Gimbal] transport error: " << e.what() << "\n";
            break;
        }

        // Main camera PWM follows L2, but only while armed; disarming (or a
        // safety trip) turns it off straight away.
        const float cam_cmd = gimbal->armed() ? controller.l2.value.load() : 0.0f;
        if (cam_cmd != main_camera.value()) main_camera.Set(cam_cmd);

        if (gimbal->fault_message() != last_fault) {
            last_fault = gimbal->fault_message();
            if (!last_fault.empty()) std::cerr << "\n[Gimbal] TRIPPED: " << last_fault << "\n";
        }

        if (++print_counter >= static_cast<int>(G::CONTROL_RATE_HZ / 10)) {
            print_counter = 0;
            const auto& y = gimbal->yaw();
            const auto& p = gimbal->pitch();
            std::cout << "\r" << std::fixed << std::setprecision(3)
                      << (gimbal->armed() ? "ARMED " : "safe  ")
                      << " yaw " << std::setw(7) << y.position << " rev "
                      << std::setw(6) << y.command_velocity << " rev/s ["
                      << turret::ToString(y.control) << "/" << ModeName(y.mode) << "]"
                      << "  pitch " << std::setw(7) << p.position << " rev "
                      << std::setw(6) << p.command_velocity << " rev/s ["
                      << turret::ToString(p.control) << "/" << ModeName(p.mode) << "]"
                      << "  " << std::setprecision(1) << y.voltage << "V"
                      << "  cam " << std::setprecision(2) << main_camera.value();
            if (vision) {
                std::cout << "  " << turret::camera::ToString(vision->mode()) << " "
                          << (vision->IsRunning() ? "on " : "off") << " "
                          << std::setprecision(1) << vision->rate_hz() << "Hz";
            }
            std::cout << "   " << std::flush;

            // Same information for the browser page.
            std::ostringstream js;
            js << std::fixed << std::setprecision(3) << "{\"state\":\""
               << (gimbal->armed() ? "ARMED" : "safe") << "\",\"yaw_rev\":" << y.position
               << ",\"pitch_rev\":" << p.position << ",\"camera\":\""
               << (vision ? std::string(turret::camera::ToString(vision->mode())) +
                                (vision->IsRunning() ? " on" : " off")
                          : std::string("none"))
               << "\",\"camera_fps\":" << (vision ? vision->rate_hz() : 0.0);
            const std::string last = snapshots.last_path();
            if (!last.empty()) {
                js << ",\"last_snapshot\":\""
                   << last.substr(last.find_last_of('/') + 1) << "\"";
            }
            js << "}";
            web.SetStatusJson(js.str());
        }

        next += period;
        std::this_thread::sleep_until(next);
    }

    // --- Shutdown -----------------------------------------------------
    std::cout << "\nShutting down...\n";
    gimbal->Disarm();
    try { gimbal->Update(); } catch (...) {}
    gimbal.reset();  // sends a final stop
    main_camera.Off();
    controller.stop();
    if (vision) vision->Close();
    web.Stop();
    gpioTerminate();
    return 0;
}
