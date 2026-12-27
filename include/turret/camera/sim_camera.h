#pragma once
// Simulated cameras on a sensor with the size, ROI steps and frame rates of the
// acA2000-165um. A SimWorld holds the plugged-in devices and the sync cable, and
// lets tests break things.
//
// They show a SimScene, which stays where it is when the gimbal turns, or
// without one a moon drifting over a noisy sky.

#include <atomic>
#include <condition_variable>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "turret/camera/camera_driver.h"
#include "turret/camera/sim_scene.h"
#include "turret/core/pose_history.h"

namespace turret::camera {

class SimWorld {
public:
    static constexpr int kWidth = 2048, kHeight = 1088;

    // `count` cameras are plugged in, serials "SIM-1", "SIM-2".
    explicit SimWorld(int count = 0);

    void Plug(const std::string& serial);
    void Unplug(const std::string& serial);
    void SetFailOpen(const std::string& serial, bool fail);
    void SetStalled(const std::string& serial, bool stalled);  // open, but no images
    void SetCableWired(bool wired);                            // default: wired
    // The simulator never runs faster than this, to spare the Pi. Default 30.
    void SetRateCap(double hz);
    // Look at `scene` from a gimbal that is at pose() right now; without a pose
    // it stays where it was last. Applies from the next start of a camera.
    void SetScene(std::shared_ptr<const SimScene> scene, std::function<std::optional<Pose>()> pose);

    std::vector<CameraInfo> List() const;
    int open_count(const std::string& serial) const;  // successful opens so far
    bool in_use(const std::string& serial) const;

private:
    friend class SimCamera;
    struct Device {
        bool plugged = false, fail_open = false, stalled = false, in_use = false;
        int plug_generation = 0;  // an old handle must not survive a replug
        int opens = 0;
    };
    mutable std::mutex mutex_;
    std::condition_variable cv_;  // pulses and unplugging
    std::map<std::string, Device> devices_;
    bool cable_ = true;
    double rate_cap_ = 30.0;
    uint64_t pulses_ = 0;         // edges seen on the cable
    std::shared_ptr<const SimScene> scene_;
    std::function<std::optional<Pose>()> pose_;
};

class SimCamera : public Camera {
public:
    SimCamera(std::shared_ptr<SimWorld> world, CameraConfig config);
    ~SimCamera() override;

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
    int SensorWidth() const override { return SimWorld::kWidth; }
    int SensorHeight() const override { return SimWorld::kHeight; }
    CameraLimits limits() const override;
    CameraReadings Readings() const override;

private:
    struct Pool;
    struct Painter;
    void Loop();
    bool WaitForExposure(std::chrono::steady_clock::time_point* next, uint64_t* pulse);
    bool Fail(const std::string& what);

    std::shared_ptr<SimWorld> world_;
    std::recursive_mutex lifecycle_;  // held while joining the thread
    mutable std::mutex mutex_;        // config_, error, triggers_
    std::condition_variable cv_;
    CameraConfig config_;
    std::string error_;
    uint64_t triggers_ = 0;
    int plug_generation_ = 0;
    std::atomic<bool> open_{false}, grabbing_{false}, stop_{false}, removed_{false};
    std::atomic<std::thread::id> thread_id_{};
    std::thread thread_;
    FrameLedger ledger_;
};

class SimDriver : public CameraDriver {
public:
    explicit SimDriver(std::shared_ptr<SimWorld> world) : world_(std::move(world)) {}
    std::vector<CameraInfo> Enumerate() override { return world_->List(); }
    std::unique_ptr<Camera> Create(const CameraConfig& config) override {
        return std::make_unique<SimCamera>(world_, config);
    }

private:
    std::shared_ptr<SimWorld> world_;
};

}  // namespace turret::camera
