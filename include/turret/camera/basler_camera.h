#pragma once
// Basler (pylon) implementation of turret::camera::Camera.
// Works with USB3 and GigE ace / ace 2 / dart cameras through the pylon
// "universal" camera class; parameter names that differ between families are
// handled internally. When the project is built without the pylon SDK, every
// call fails cleanly and `BaslerCamera::Available()` returns false.

#include <atomic>
#include <memory>
#include <thread>
#include <vector>

#include "turret/camera/camera.h"

namespace turret::camera {

class BaslerCamera : public Camera {
public:
    explicit BaslerCamera(CameraConfig config = {});
    ~BaslerCamera() override;

    BaslerCamera(const BaslerCamera&) = delete;
    BaslerCamera& operator=(const BaslerCamera&) = delete;

    // True if this binary was built against the pylon SDK.
    static bool Available();
    static std::vector<CameraInfo> ListDevices();

    bool Open() override;
    void Close() override;
    bool IsOpen() const override;

    bool Configure(const CameraConfig& config) override;
    const CameraConfig& config() const override { return config_; }

    bool Start(FrameCallback callback) override;
    void Stop() override;
    bool IsGrabbing() const override { return grabbing_; }

    bool SetRoiOffset(int offset_x, int offset_y) override;
    bool SetExposure(double exposure_us) override;
    bool SoftwareTrigger() override;

    CameraInfo info() const override;
    double ResultingFrameRate() const override;
    int SensorWidth() const override;
    int SensorHeight() const override;

    // Escape hatch for features not covered above (GenICam node name/value).
    bool SetParameter(const std::string& name, const std::string& value);
    std::string GetParameter(const std::string& name) const;

private:
    void GrabLoop();

    struct Impl;
    std::unique_ptr<Impl> impl_;
    CameraConfig config_;
    std::atomic<bool> grabbing_{false};
    std::thread grab_thread_;
};

}  // namespace turret::camera
