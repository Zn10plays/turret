#pragma once
// Follows an object in the camera image and points the gimbal at it. It aims
// only: the trigger is always a person's.
//
//   camera thread of the FrameHub   OnFrame(): finds the target, leaves an AimPoint
//   motion thread                   Read(): carries it on to the present moment
//   a thread of its own             status, 20 times a second; ends what has dried up
//
// Without a target no picture is looked at and all threads sleep.

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "turret/calib/calibration_service.h"
#include "turret/camera/camera_manager.h"
#include "turret/core/config.h"
#include "turret/core/pose_history.h"
#include "turret/core/state.h"
#include "turret/input/control_source.h"
#include "turret/track/follower.h"
#include "turret/track/tracker_control.h"

namespace turret {

class Tracker : public ControlSource, public TrackerControl {
public:
    struct Deps {
        camera::CameraManager* cameras = nullptr;
        const PoseHistory* poses = nullptr;
        std::function<CameraModel(const std::string& camera)> model;
        std::function<void(const Observation&)> observer;   // may be empty
        StateStore* state = nullptr;
    };
    Tracker(const TrackConfig& config, Deps deps);
    ~Tracker() override;

    void Start();
    void Stop();

    bool Lock(const std::string& camera, double x, double y, std::optional<std::chrono::steady_clock::time_point> taken,
              bool steer, SourceId person, std::string* error) override;
    void Drop() override;

    SourceId id() const override { return SourceId::Tracker; }
    // Connected only while it steers. Aims once the target is confirmed.
    SourceInput Read(Clock::time_point now) override;
    void Overridden() override;

private:
    struct Aim {
        uint64_t target = 0;                 // which one it belongs to
        Clock::time_point made{};
        track::AimPoint point;
    };
    void OnFrame(const std::string& camera, const camera::Frame& frame);
    void Watch();
    void EndSteering(uint64_t target, const char* why);   // m_ held
    void End(const std::string& why);                     // m_ held

    const TrackConfig config_;
    const Deps deps_;
    const Clock::duration dry_;              // no result for this long: stop steering

    std::mutex m_;                           // the block below; held briefly
    std::condition_variable cv_;
    bool running_ = false, stopping_ = false;
    uint64_t target_ = 0;                    // 0 = none
    uint64_t last_target_ = 0;
    Pixel point_;                            // where it was selected
    std::string camera_;
    TrackStatus status_;
    bool changed_ = false;                   // publish now
    Clock::time_point last_frame_{};         // or when it was selected
    std::string steering_message_;           // why it no longer steers
    uint64_t taken_ = 0;                     // target whose steering the motion thread ended

    std::atomic<uint64_t> steer_{0};         // the target the gimbal follows; 0 = watching only
    std::atomic<SourceId> person_{SourceId::None};   // for whom

    std::mutex aim_m_;                       // Read() never waits for it
    Aim aim_;
    Aim read_;                               // motion thread: its copy
    uint64_t rested_ = 0;                    // motion thread: target it was at rest for

    // Frame threads, one at a time.
    std::mutex work_m_;
    track::Follower follower_;
    uint64_t following_ = 0;
    Clock::time_point last_pose_{}, last_result_{};
    bool pose_lost_ = false;
    double fps_ = 0, latency_ms_ = 0;

    std::unique_ptr<camera::Subscription> left_, right_;
    std::thread thread_;
};

}  // namespace turret
