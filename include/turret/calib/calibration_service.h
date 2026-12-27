#pragma once
// Holds the CameraModel of each camera, loads and saves them
// (calibration_file.h), and works out how a camera sits on the head from what
// the tracker sees while the gimbal moves (motion_solver.h).
//
// Best known first: the camera's file, cameras.lens_mm, a guess. A thread of
// its own watches which cameras are there, takes over files changed by hand or
// by turret_calibrate, writes files and does the calculation.

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "turret/calib/calibration_control.h"
#include "turret/calib/calibration_file.h"
#include "turret/calib/camera_model.h"
#include "turret/calib/motion_solver.h"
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
    ~CalibrationService() override;   // saves what isn't saved yet

    // The best model known right now. Any thread, quick.
    CameraModel ModelFor(const std::string& camera) const;
    // From the tracker's thread, for every image a target was found in.
    void Observe(const Observation& o);

    bool SetCrosshair(const std::string& camera, double x, double y, std::string* error) override;
    bool StartMotion(const std::string& camera, std::string* error) override;
    bool FinishMotion(std::string* error) override;
    void CancelMotion() override;

private:
    using Clock = std::chrono::steady_clock;

    struct Role {
        std::string serial;            // last one seen
        int width = 0, height = 0;     // full sensor
        std::optional<bool> upside_down;   // none = camera not seen yet
        RoiStatus roi;
        CameraModel model;
        std::optional<Pixel> unsaved_crosshair;
    };
    // The worker's own, no lock needed.
    struct File {
        std::string serial, path;
        std::string stamp;             // changes when the file does
        StoredCalibration stored;
        bool foreign = false;          // made for another camera: not used, not touched
        int width = 0, height = 0;     // the model was made for
    };
    // One calibration by motion.
    struct Run {
        int role = 0;
        uint64_t id = 0;
        std::string serial;
        bool upside_down = false;
        bool solving = false;
        std::map<int, MotionSample> cells;   // one look per cell of the picture
        Clock::time_point last_seen{};       // any look at all
        Clock::time_point last_good{};
        std::string trouble;                 // why the last look was no use
        Pixel last;
    };
    // How well the parts of the picture (3x3) are covered.
    struct Coverage {
        int samples = 0, parts = 0;
        int count[3][3] = {};
        bool enough = false;
    };

    void Loop();
    void Step();
    void LookLocked(int i);
    void UpdateRole(int i);
    bool Save(File* f, std::string* error);
    void CheckRun();
    void Solve();
    Coverage CoverageLocked() const;
    std::string GuideLocked(const Coverage& c) const;
    void EndRunLocked(const std::string& message);
    void PublishLocked();

    const CamerasConfig config_;
    StateStore& state_;
    File files_[2];

    mutable std::mutex m_;
    std::condition_variable cv_;
    bool stop_ = false, wake_ = false;
    Role roles_[2];                    // left, right
    std::optional<Run> run_;
    uint64_t runs_ = 0;
    std::string message_;
    std::thread thread_;               // last: uses the rest
};

}  // namespace turret
