#pragma once
// A synchronised pair of cameras. Works on the abstract Camera interface, so
// the cameras can be Basler or anything else that implements it.
//
// Sync modes:
//   FreeRun       both cameras free-run; frames paired by arrival time
//                 (no true sync - fine for bring-up only).
//   Software      the rig fires a software trigger on both cameras.
//   External      both cameras triggered from an external signal on their
//                 trigger line (e.g. a function generator or the Pi).
//   MasterSlave   left free-runs at max rate and outputs ExposureActive on
//                 `master_output_line`; right is hardware-triggered from its
//                 `slave_input_line`. Wire left.output -> right.input.
//
// Both cameras always get the same ROI size/binning so stereo matching works.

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
};

using StereoCallback = std::function<void(const StereoFrame&)>;

class StereoRig {
public:
    StereoRig(std::unique_ptr<Camera> left, std::unique_ptr<Camera> right, StereoConfig config);
    ~StereoRig();

    // Convenience: two BaslerCameras from the config.
    static std::unique_ptr<StereoRig> CreateBasler(const StereoConfig& config);

    bool Open();       // open + configure both
    bool Start(StereoCallback callback);
    void Stop();
    void Close();
    bool IsRunning() const { return running_; }

    // Same ROI on both cameras (restarts streaming if needed).
    bool SetRoi(const Roi& roi);
    // Shift the ROI on both cameras while streaming (e.g. to follow a target).
    bool MoveRoi(int offset_x, int offset_y);
    bool SetExposure(double exposure_us);

    StereoStats stats() const;
    Camera& left() { return *left_; }
    Camera& right() { return *right_; }
    const StereoConfig& config() const { return config_; }

private:
    void ApplySync();
    void OnFrame(bool is_left, const Frame& frame);
    void TriggerLoop();
    double ComputeToleranceMs() const;

    std::unique_ptr<Camera> left_;
    std::unique_ptr<Camera> right_;
    StereoConfig config_;
    StereoCallback callback_;

    std::atomic<bool> running_{false};
    std::thread trigger_thread_;

    mutable std::mutex mutex_;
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
