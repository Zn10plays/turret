#include "turret/calib/calibration_service.h"

namespace turret {
namespace {
constexpr double kGuessedLensMm = 12;
constexpr int kSensorWidth = 2048, kSensorHeight = 1088;   // acA2000-165um
int Index(const std::string& camera) { return camera == "left" ? 0 : 1; }
}  // namespace

CalibrationService::CalibrationService(const CamerasConfig& config, StateStore& state)
    : config_(config), state_(state) {
    for (CameraModel& m : models_) {
        const bool known = config.lens_mm > 0;
        m = CameraModel::FromLens(kSensorWidth, kSensorHeight, known ? config.lens_mm : kGuessedLensMm, config.pixel_um);
        if (!known) m.source = "guess";
    }
    Publish();
}

CameraModel CalibrationService::ModelFor(const std::string& camera) const {
    std::lock_guard<std::mutex> l(m_);
    return models_[Index(camera)];
}

void CalibrationService::Observe(const Observation&) {}

bool CalibrationService::SetCrosshair(const std::string&, double, double, std::string* error) {
    *error = "not implemented yet";
    return false;
}
bool CalibrationService::StartMotion(const std::string&, std::string* error) {
    *error = "not implemented yet";
    return false;
}
bool CalibrationService::FinishMotion(std::string* error) {
    *error = "not implemented yet";
    return false;
}
void CalibrationService::CancelMotion() {}

void CalibrationService::Publish() {
    CalibrationStatus s;
    s.cameras = {ToGeometry("left", models_[0]), ToGeometry("right", models_[1])};
    state_.SetCalibration(std::move(s));
}

}  // namespace turret
