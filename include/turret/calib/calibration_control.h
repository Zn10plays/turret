#pragma once
// What the web server may ask of the camera calibration. Thread-safe, and
// returns quickly: results show up in CalibrationStatus.

#include <string>

namespace turret {

class CalibrationControl {
public:
    virtual ~CalibrationControl() = default;
    // Where the launcher points, in full sensor pixels of this camera. Saved.
    virtual bool SetCrosshair(const std::string& camera, double x, double y, std::string* error) = 0;
    // Calibration by motion: the tracker watches a fixed object while the
    // operator moves the gimbal; Finish computes and saves the result.
    virtual bool StartMotion(const std::string& camera, std::string* error) = 0;
    virtual bool FinishMotion(std::string* error) = 0;
    virtual void CancelMotion() = 0;
};

}  // namespace turret
