#pragma once
// Basler (pylon) implementation of turret::camera::Camera.
// Works with USB3 and GigE ace / ace 2 / dart cameras through the pylon
// "universal" camera class; parameter names that differ between families are
// handled internally. When the project is built without the pylon SDK, every
// call fails cleanly and `BaslerCamera::Available()` returns false.

#include <atomic>
#include <memory>
#include <mutex>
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
    // usb_only takes about 1 ms; the full search asks the network for GigE
    // cameras and takes 250 ms.
    static std::vector<CameraInfo> ListDevices(bool usb_only = false);

    bool Open() override;
    void Close() override;
    bool IsOpen() const override { return open_; }
    bool IsRemoved() const override;
    std::string last_error() const override;

    bool Configure(const CameraConfig& config) override;
    CameraConfig config() const override;

    bool Start(FrameCallback callback) override;
    void Stop() override;
    bool IsGrabbing() const override { return grabbing_; }

    bool SetRoiOffset(int offset_x, int offset_y) override;
    bool SetExposure(double exposure_us) override;
    bool SetGain(double gain_db) override;
    bool SoftwareTrigger() override;

    CameraInfo info() const override;
    double ResultingFrameRate() const override;
    int SensorWidth() const override;
    int SensorHeight() const override;
    CameraLimits limits() const override;
    CameraReadings Readings() const override;

    // Escape hatch for features not covered above (GenICam node name/value).
    bool SetParameter(const std::string& name, const std::string& value);
    std::string GetParameter(const std::string& name) const;

private:
    void GrabLoop(std::string name, std::string pixel_format);
    bool Fail(const std::string& what) const;  // log + remember; returns false

    struct Impl;
    std::unique_ptr<Impl> impl_;

    // Locks, always taken in this order. The grab thread must never need
    // lifecycle_, because Stop() joins it while holding that.
    std::recursive_mutex lifecycle_;               // open/configure/start/stop
    mutable std::recursive_mutex device_;          // node map, config_, limits_
    mutable std::mutex error_mutex_;

    CameraConfig config_;
    CameraLimits limits_;
    mutable std::string last_error_;
    std::atomic<bool> open_{false};
    std::atomic<bool> grabbing_{false};
    std::atomic<bool> stop_requested_{false};
    std::atomic<bool> removed_{false};
    std::atomic<std::thread::id> grab_thread_id_{};
    std::thread grab_thread_;
    FrameLedger ledger_;
};

// Drop pylon's process-wide state once no camera or Frame uses it, so another
// process can open the cameras. BaslerDriver keeps it loaded in between,
// because loading it for every device search is slow.
class PylonSession {
public:
    PylonSession();
    ~PylonSession();
    PylonSession(const PylonSession&) = delete;
    PylonSession& operator=(const PylonSession&) = delete;
};

}  // namespace turret::camera
