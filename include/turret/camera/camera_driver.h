#pragma once
// Where cameras come from: finds devices and creates Camera objects. Chosen by
// `cameras.driver` in the config; a new camera type means one new driver here.

#include <memory>
#include <vector>

#include "turret/camera/camera.h"

namespace turret {
struct CamerasConfig;
}

namespace turret::camera {

class CameraDriver {
public:
    virtual ~CameraDriver() = default;
    // Everything connected, including cameras already open here.
    virtual std::vector<CameraInfo> Enumerate() = 0;
    // A camera for config.serial, not opened yet. Never nullptr.
    virtual std::unique_ptr<Camera> Create(const CameraConfig& config) = 0;
    // Let go of process-wide driver state (all cameras are closed), so another
    // process can use the devices. The next Enumerate()/Create() resumes.
    virtual void Suspend() {}
    // Why no camera can ever be found, e.g. "built without the pylon SDK".
    virtual std::string unavailable() const { return {}; }
};

// "basler" or "sim" from the config; nullptr for "none".
std::unique_ptr<CameraDriver> MakeCameraDriver(const CamerasConfig& config);

}  // namespace turret::camera
