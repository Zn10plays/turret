#pragma once
// Follows one target through time: Acquire -> Track -> Coast -> Reacquire ->
// Off. Combines the image step with the filter of the target's direction. No
// threads and no clock of its own: whoever has a picture calls Process().

#include <array>
#include <chrono>
#include <optional>
#include <string>

#include "turret/calib/camera_model.h"
#include "turret/core/config.h"
#include "turret/core/pose_history.h"
#include "turret/core/state.h"
#include "turret/track/direction_filter.h"
#include "turret/track/image_tracker.h"

namespace turret::track {

struct Picture {
    GrayImage image;
    int offset_x = 0, offset_y = 0;             // of the ROI on the sensor
    std::chrono::steady_clock::time_point time; // middle of the exposure
    // The gimbal at that time. Nothing: not known, it is taken as still.
    std::optional<Pose> gimbal;
};

// Where the gimbal should point, and how that moves on. In rev, rev/s.
struct AimPoint {
    std::chrono::steady_clock::time_point time;
    Angles at, velocity;
    Angles After(double seconds) const { return {at.yaw + velocity.yaw * seconds, at.pitch + velocity.pitch * seconds}; }
};

class Follower {
public:
    explicit Follower(const TrackConfig& config) : config_(config) {}

    // Follow what is at this point (full sensor pixels) of the next picture.
    void Start(Pixel point);
    // Pictures in order of time.
    void Process(const Picture& p, const CameraModel& model);

    TrackState state() const { return state_; }
    const std::string& message() const { return message_; }   // why it is Off
    Pixel pixel() const { return pixel_; }      // measured or predicted
    double width() const { return width_; }
    double height() const { return height_; }
    double confidence() const { return confidence_; }
    Angles direction() const { return filter_.at(); }
    // Found in the last picture, and surely the target.
    bool confident() const { return confident_; }
    // Not before the target is confirmed. While searching for it, the last
    // place it may have been, at rest.
    std::optional<AimPoint> aim() const { return aim_; }

private:
    using Clock = std::chrono::steady_clock;
    bool Measure(const Picture& p, const CameraModel& model, const Pose& pose, Pixel expected, double dt);
    void Rebase(const CameraModel& model, const Pose& pose);
    void UpdateAim(const Picture& p, const CameraModel& model, const Pose& pose);
    void End(const std::string& why);
    void Remember(Clock::time_point t);
    void Before(Clock::time_point t);

    const TrackConfig config_;
    ImageTracker image_;
    DirectionFilter filter_;
    TrackState state_ = TrackState::Off;
    std::string message_;

    Pixel start_;
    bool started_ = false;            // the first picture has been taken
    int good_ = 0;                    // pictures in a row it was found in
    struct Past { Clock::time_point time; DirectionFilter filter; };
    std::array<Past, 32> past_;       // the filter after the last pictures with the target
    size_t remembered_ = 0;
    Clock::time_point last_{}, since_{}, seen_{}, slow_{};   // picture, state, target, below max_speed
    CameraModel model_;
    Pose pose_;
    bool pose_known_ = false;

    Pixel pixel_;
    double width_ = 0, height_ = 0, confidence_ = 0;
    bool confident_ = false;
    std::optional<AimPoint> aim_;
};

}  // namespace turret::track
