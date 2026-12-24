#pragma once
// Vision: "whatever Basler cameras are plugged in", as one object.
//
// The stereo pair is being brought up one camera at a time, so the app must
// work with zero, one, or two cameras. Vision looks at what is connected and
// picks a mode:
//
//   both left + right present  -> Stereo     (StereoRig, synced pairs)
//   only one present           -> MonoLeft / MonoRight (single free-running camera)
//   none / no pylon            -> Vision::Open() returns nullptr
//
// Role assignment: a role with a serial in its CameraConfig only matches that
// camera. A role with an empty serial takes any camera not claimed by the
// other role (right is resolved first). So with RIGHT_SERIAL set and
// LEFT_SERIAL empty, plugging in a second camera turns on stereo with no
// code change - set LEFT_SERIAL once known to make it explicit.

#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include "turret/camera/stereo_rig.h"

namespace turret::camera {

enum class CameraRole { Left, Right };
enum class VisionMode { Stereo, MonoLeft, MonoRight };

const char* ToString(CameraRole role);
const char* ToString(VisionMode mode);

// Called for each frame in mono mode (on the camera's grab thread).
using MonoCallback = std::function<void(CameraRole role, const Frame& frame)>;

class Vision {
public:
    // Detects cameras and opens/configures them. nullptr if nothing usable.
    static std::unique_ptr<Vision> Open(const StereoConfig& config);
    ~Vision();

    VisionMode mode() const { return mode_; }
    bool is_stereo() const { return mode_ == VisionMode::Stereo; }

    // Start streaming. Only the callback matching the mode is used.
    bool Start(StereoCallback on_stereo, MonoCallback on_mono);
    void Stop();
    void Close();
    bool IsRunning() const;

    // Live ROI move (all active cameras) and the ROI currently in use.
    bool MoveRoi(int offset_x, int offset_y);
    Roi roi() const;

    // Frames (mono) or pairs (stereo) per second, ~1 s window.
    double rate_hz() const;

private:
    Vision() = default;
    void CountFrame();

    VisionMode mode_ = VisionMode::MonoRight;
    std::unique_ptr<StereoRig> stereo_;
    std::unique_ptr<Camera> mono_;

    // Rate counter; in stereo mode it is fed from two grab threads.
    mutable std::mutex rate_mutex_;
    uint64_t window_frames_ = 0;
    double rate_hz_ = 0.0;
    std::chrono::steady_clock::time_point window_start_;
};

}  // namespace turret::camera
