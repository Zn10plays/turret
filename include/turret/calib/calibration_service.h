#pragma once
// Holds the CameraModel of each camera, loads and saves them, and works out how
// a camera sits on the head from what the tracker sees while the gimbal moves.
//
// Stub: only knows the lens from the config.

#include <functional>
#include <mutex>
#include <string>

#include "turret/calib/calibration_control.h"
#include "turret/calib/camera_model.h"
#include "turret/core/config.h"
#include "turret/core/pose_history.h"
#include "turret/core/state.h"

namespace turret {

// One look at a target, by the tracker.
struct Observation {
    std::string camera;
    Pose gimbal;             // at the time of the exposure
    Pixel pixel;
    double confidence = 0;   // 0..1
};

class CalibrationService : public CalibrationControl {
public:
    CalibrationService(const CamerasConfig& config, StateStore& state);

    // The best model known right now. Any thread, quick.
    CameraModel ModelFor(const std::string& camera) const;
    // From the tracker's thread, for every image a target was found in.
    void Observe(const Observation& o);

    bool SetCrosshair(const std::string& camera, double x, double y, std::string* error) override;
    bool StartMotion(const std::string& camera, std::string* error) override;
    bool FinishMotion(std::string* error) override;
    void CancelMotion() override;

private:
    void Publish();

    const CamerasConfig config_;
    StateStore& state_;
    mutable std::mutex m_;
    CameraModel models_[2];   // left, right
};

}  // namespace turret
