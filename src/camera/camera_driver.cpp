#include "turret/camera/camera_driver.h"

#include "turret/camera/basler_camera.h"
#include "turret/camera/sim_camera.h"
#include "turret/core/config.h"

namespace turret::camera {
namespace {

// USB cameras only: this search runs every few seconds next to a streaming
// camera, and the one for GigE cameras would block the worker for 250 ms.
class BaslerDriver : public CameraDriver {
public:
    std::vector<CameraInfo> Enumerate() override {
        Resume();
        return BaslerCamera::ListDevices(true);
    }
    std::unique_ptr<Camera> Create(const CameraConfig& config) override {
        Resume();
        return std::make_unique<BaslerCamera>(config);
    }
    void Suspend() override { session_.reset(); }
    std::string unavailable() const override {
        return BaslerCamera::Available() ? "" : "built without the pylon SDK";
    }

private:
    void Resume() { if (!session_) session_ = std::make_unique<PylonSession>(); }
    std::unique_ptr<PylonSession> session_;
};

}  // namespace

std::unique_ptr<CameraDriver> MakeCameraDriver(const CamerasConfig& config) {
    if (config.driver == "basler") return std::make_unique<BaslerDriver>();
    if (config.driver == "sim") return std::make_unique<SimDriver>(std::make_shared<SimWorld>(config.sim_count));
    return nullptr;
}

}  // namespace turret::camera
