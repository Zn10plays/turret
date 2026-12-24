#pragma once
// A synchronised pair of cameras. Works on the abstract Camera interface, so
// the cameras can be Basler or anything else that implements it.
//
// Sync modes:
//   FreeRun       both cameras free-run; frames paired by arrival time
//                 (no true sync, halves can be half a frame apart).
//   Software      the rig fires a software trigger on both cameras.
//   External      both cameras triggered from an external signal on their
//                 trigger line (e.g. a function generator or the Pi).
//   MasterSlave   left free-runs at max rate and outputs ExposureActive on
//                 `master_output_line`; right is hardware-triggered from its
//                 `slave_input_line`. Wire left.output -> right.input.
//
// Both cameras always get the same ROI size/binning so stereo matching works;
// their offsets may differ.
//
// Threads: calls may come from any thread. Stop() from a callback only asks
// the rig to stop; a later Stop()/Close() from another thread finishes it.
// Start/SetRoi/Close must not be called from a callback.

#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>

#include "turret/camera/camera.h"

namespace turret::camera {

enum class StereoSync { FreeRun, Software, External, MasterSlave };

struct StereoConfig {
    CameraConfig left;
    CameraConfig right;
    StereoSync sync = StereoSync::MasterSlave;

    std::string master_output_line = "Line2";
    std::string slave_input_line = "Line1";
    std::string external_input_line = "Line1";

    double software_trigger_hz = 0.0;  // Software mode; <= 0 -> as fast as possible
    double pair_tolerance_ms = 0.0;    // <= 0 -> derived from frame rate
};

struct StereoFrame {
    Frame left;
    Frame right;
    uint64_t pair_number = 0;
    double skew_ms = 0.0;  // host arrival-time difference between the two
};

struct StereoStats {
    uint64_t pairs = 0;
    uint64_t dropped_left = 0;
    uint64_t dropped_right = 0;
    double pair_rate_hz = 0.0;
    double skew_ms = 0.0;  // of the last pair
};

using StereoCallback = std::function<void(const StereoFrame&)>;
// Every frame of either camera, paired or not (on that camera's grab thread).
using StereoTap = std::function<void(bool is_left, const Frame&)>;

class StereoRig {
public:
    StereoRig(std::shared_ptr<Camera> left, std::shared_ptr<Camera> right, StereoConfig config);
    ~StereoRig();  // stops; the cameras close when their last owner lets go

    // Convenience: two BaslerCameras from the config.
    static std::unique_ptr<StereoRig> CreateBasler(const StereoConfig& config);

    // Open (if needed) and configure both. When Open() or Start() fails,
    // nothing is left streaming and failed_camera() says which one it was.
    bool Open();
    bool Start(StereoCallback callback, StereoTap tap = nullptr);
    void Stop();
    void Close();
    bool IsRunning() const { return running_; }
    Camera* failed_camera() const { return failed_; }

    // Same ROI on both cameras (restarts streaming if needed).
    bool SetRoi(const Roi& roi);
    // Shift the ROI on both cameras while streaming (e.g. to follow a target).
    bool MoveRoi(int offset_x, int offset_y);
    bool SetExposure(double exposure_us);
    // Call after changing a camera's exposure directly: the frame rate, and
    // with it the time allowed between the halves of a pair, may have moved.
    void RefreshTolerance();

    StereoStats stats() const;
    Camera& left() { return *left_; }
    Camera& right() { return *right_; }
    StereoConfig config() const;

private:
    void ApplySync();
    void OnFrame(bool is_left, const Frame& frame);
    void TriggerLoop();
    double ComputeToleranceMs() const;

    std::shared_ptr<Camera> left_;
    std::shared_ptr<Camera> right_;
    StereoCallback callback_;  // set only while stopped
    StereoTap tap_;
    std::atomic<Camera*> failed_{nullptr};

    // Held while joining camera threads, so callbacks must never need it.
    std::recursive_mutex lifecycle_;
    std::atomic<bool> running_{false};
    std::thread trigger_thread_;

    mutable std::mutex mutex_;  // everything below
    StereoConfig config_;
    std::condition_variable pair_cv_;
    std::deque<Frame> left_queue_;
    std::deque<Frame> right_queue_;
    StereoStats stats_;
    double tolerance_ms_ = 10.0;
    std::chrono::steady_clock::time_point rate_window_start_;
    uint64_t rate_window_pairs_ = 0;
};

const char* ToString(StereoSync sync);

}  // namespace turret::camera
