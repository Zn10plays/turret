// The turret service: wires the modules together and waits to be stopped.
// Everything interesting lives in the modules; see docs/development.md.
//
//   turretd --config config/dev.yaml      simulated, no root, port 8081
//   turretd --config FILE --check         validate the config and exit
//
// Nothing here is needed for the turret to start: motors, cameras, controller
// and network may all be missing and are picked up when they appear. Only a
// bad config, a second instance or a taken web port stop it.

#include <signal.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "turret/calib/calibration_service.h"
#include "turret/camera/camera_manager.h"
#include "turret/camera/sim_camera.h"
#include "turret/core/commands.h"
#include "turret/core/config.h"
#include "turret/core/loan_broker.h"
#include "turret/core/log.h"
#include "turret/core/network_nm.h"
#include "turret/core/pose_history.h"
#include "turret/core/sd_notify.h"
#include "turret/core/state.h"
#include "turret/input/ps4_source.h"
#include "turret/input/web_source.h"
#include "turret/motion/motion_controller.h"
#include "turret/stream/frame_note.h"
#include "turret/track/tracker.h"
#include "turret/trigger/trigger_output.h"
#include "turret/web/server.h"

#ifndef TURRET_VERSION
#define TURRET_VERSION "unknown"
#endif

using namespace turret;

namespace {

// Opening the pi3hat and motors may hold the motion thread for a moment.
constexpr auto kMotionStuck = std::chrono::seconds(5);

int Usage(int code) {
    (code ? std::cerr : std::cout) << "usage: turretd --config FILE [--check] | --version\n";
    return code;
}

// Simulated cameras look at a scene that stays put while the gimbal turns.
std::unique_ptr<camera::CameraDriver> MakeCameras(const CamerasConfig& cfg, const PoseHistory& poses) {
    if (cfg.driver != "sim") return camera::MakeCameraDriver(cfg);
    auto world = std::make_shared<camera::SimWorld>(cfg.sim_count);
    world->SetScene(std::make_shared<camera::SimScene>(camera::SimScene::Default(camera::SimScene::DefaultLens())),
                    [&poses] { return poses.Get(PoseHistory::Clock::now()); });
    return std::make_unique<camera::SimDriver>(world);
}

// L2: drop the target, or lock on to what is under the crosshair.
void ToggleTrack(const StateStore& state, TrackerControl& tracker) {
    const SystemState s = state.Get();
    if (s.track.state != TrackState::Off) return tracker.Drop();
    for (const CameraStatus& camera : s.vision.cameras) {
        if (camera.state != CameraState::Streaming) continue;
        for (const CameraGeometry& g : s.calibration.cameras) {
            if (g.camera != camera.name) continue;
            std::string error;
            if (!tracker.Lock(g.camera, g.crosshair_x, g.crosshair_y, std::nullopt, true, SourceId::Ps4, &error))
                LOG_WARN("ps4") << "can't lock on: " << error;
            return;
        }
    }
    LOG_WARN("ps4") << "can't lock on: no camera is streaming";
}

int Run(const Config& cfg) {
    // Block the stop signals before any thread exists, so only the main
    // thread's sigtimedwait() below ever sees them.
    sigset_t stop_signals;
    sigemptyset(&stop_signals);
    sigaddset(&stop_signals, SIGINT);
    sigaddset(&stop_signals, SIGTERM);
    pthread_sigmask(SIG_BLOCK, &stop_signals, nullptr);
    signal(SIGPIPE, SIG_IGN);

    // First of all: it forks, and logging starts a thread.
    const std::unique_ptr<TriggerOutput> trigger = OpenTriggerOutput(cfg.trigger);

    LOG_INFO("turretd") << cfg.service.name << " " << TURRET_VERSION << " starting";

    // Order matters: things are destroyed in reverse, users before what they use.
    StateStore state;
    MotionCommandQueue commands;
    PoseHistory poses;
    WebSource web_source(cfg.motion.teleop, std::chrono::milliseconds(cfg.input.web_jog_timeout_ms));
    camera::CameraManager cameras(cfg.cameras, cfg.service.state_dir, state, MakeCameras(cfg.cameras, poses));

    CalibrationService calibration(cfg.cameras, state);
    Tracker tracker(cfg.track, {&cameras, &poses,
                                [&](const std::string& camera) { return calibration.ModelFor(camera); },
                                [&](const Observation& o) { calibration.Observe(o); }, &state});

    cameras.SetVideoNote([&](const std::string& camera, const camera::Frame& frame) {
        const std::optional<Pose> gimbal = poses.Get(frame.exposure_time);
        const TrackStatus t = state.Get().track;
        std::optional<stream::TargetBox> box;
        if (t.state != TrackState::Off && t.camera == camera) {
            box = {t.x, t.y, t.width, t.height};
            // The tracker's last look may be of an earlier picture.
            if (gimbal && t.state != TrackState::Acquire) {
                const auto p = calibration.ModelFor(camera).Project({t.yaw, t.pitch}, {gimbal->yaw, gimbal->pitch});
                if (p) { box->x = p->x; box->y = p->y; }
            }
        }
        return stream::FrameNote(frame, gimbal, box);
    });

    std::unique_ptr<Ps4Source> ps4;
    if (cfg.input.ps4_enabled) {
        Ps4Callbacks cb{
            [&] { cameras.SetStreaming(!state.Get().vision.want_streaming); },
            [&](int dx, int dy) { cameras.NudgeRoi(dx, dy); },
            [&] {
                std::string msg;
                if (!cameras.RequestSnapshot(&msg)) LOG_WARN("ps4") << "snapshot: " << msg;
            },
            [&] { ToggleTrack(state, tracker); }};
        ps4 = std::make_unique<Ps4Source>(cfg.motion.teleop, commands, state, cb);
    }

    // Who may move the gimbal, highest priority first.
    std::vector<ControlSource*> sources;
    if (ps4) sources.push_back(ps4.get());
    sources.push_back(&web_source);
    if (cfg.track.enabled) sources.push_back(&tracker);
    MotionController motion(cfg.motion, [&] { return OpenMotorBus(cfg.motion.driver); }, state,
                            commands, sources, {trigger.get(), &poses});

    // First of all to start: it is also the check for a second instance, which
    // must not get as far as touching the hardware.
    std::unique_ptr<LoanBroker> broker;
    if (!cfg.service.loan_socket.empty()) {
        std::error_code ec;
        std::filesystem::create_directories(std::filesystem::path(cfg.service.loan_socket).parent_path(), ec);
        LoanBroker::Options o;
        o.socket_path = cfg.service.loan_socket;
        // sudo members are root-equivalent already, so this gives nothing away.
        if (geteuid() == 0) o.group = "sudo";
        broker = std::make_unique<LoanBroker>(o, std::vector<Loanable*>{&motion, &cameras});
        std::string error;
        if (!broker->Start(&error)) {
            LOG_ERROR("turretd") << error;
            return 1;
        }
    }

    NmOptions nm;
    nm.control = cfg.service.network_control;
    NmNetwork network(nm);

    web::ServerDeps deps;
    deps.state = &state;
    deps.motion = &commands;
    deps.source = &web_source;
    deps.cameras = &cameras;
    deps.video = &cameras;
    deps.network = &network;
    deps.tracker = &tracker;
    deps.calibration = &calibration;
    deps.service_name = cfg.service.name;
    deps.snapshot_dir = cfg.cameras.snapshot_dir;
    deps.version = TURRET_VERSION;
    web::Server server(cfg.web, deps);
    if (cfg.web.enabled) {
        std::string error;
        if (!server.Start(&error)) {
            LOG_ERROR("turretd") << error;
            return 1;
        }
    }

    motion.Start();
    if (ps4) ps4->Start();
    cameras.Start();
    tracker.Start();

    LOG_INFO("turretd") << "ready; motors stay off until armed";
    SdNotify("READY=1");
    const int watchdog_ms = SdWatchdogMs();
    const int tick_ms = watchdog_ms > 0 ? std::clamp(watchdog_ms / 3, 100, 1000) : 1000;
    const timespec tick{tick_ms / 1000, (tick_ms % 1000) * 1000000L};
    int sig;
    while ((sig = sigtimedwait(&stop_signals, nullptr, &tick)) < 0) {
        // Not feeding the watchdog makes systemd restart us; the motors have
        // stopped by themselves long before (moteus watchdog).
        if (state.MotionAge() < kMotionStuck) SdNotify("WATCHDOG=1");
    }

    LOG_INFO("turretd") << "stopping (" << strsignal(sig) << ")";
    SdNotify("STOPPING=1");
    if (ps4) ps4->Stop();  // first, so that nothing can arm after the disarm
    commands.Push({MotionCommand::Type::Disarm, SourceId::None, 0, 0});
    server.Stop();
    if (broker) broker->Stop();
    motion.Stop();
    tracker.Stop();
    cameras.Stop();
    LOG_INFO("turretd") << "stopped";
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    std::string config_path;
    bool check = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--config" && i + 1 < argc) config_path = argv[++i];
        else if (a == "--check") check = true;
        else if (a == "--version") { std::cout << TURRET_VERSION << "\n"; return 0; }
        else if (a == "--help" || a == "-h") return Usage(0);
        else return Usage(2);
    }
    if (config_path.empty()) return Usage(2);

    try {
        const Config cfg = LoadConfig(config_path);
        if (check) { std::cout << config_path << " is valid\n"; return 0; }
        return Run(cfg);
    } catch (const std::exception& e) {
        std::cerr << "turretd: " << e.what() << "\n";
        return 1;
    }
}
