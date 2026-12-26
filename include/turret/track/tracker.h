#pragma once
// Follows an object in the camera image and points the gimbal at it. It aims
// only: the trigger is always a person's.
//
// Stub: refuses every target.

#include <functional>
#include <string>

#include "turret/calib/calibration_service.h"
#include "turret/camera/camera_manager.h"
#include "turret/core/config.h"
#include "turret/core/pose_history.h"
#include "turret/core/state.h"
#include "turret/input/control_source.h"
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

    bool Lock(const std::string& camera, double x, double y, bool steer, std::string* error) override;
    void Drop() override;

    SourceId id() const override { return SourceId::Tracker; }
    SourceInput Read(Clock::time_point now) override;
    void Overridden() override;

private:
    const TrackConfig config_;
    const Deps deps_;
};

}  // namespace turret
