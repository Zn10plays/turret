#include "turret/calib/calibration_service.h"

#include <sys/stat.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "turret/core/log.h"

namespace turret {
namespace {

using std::chrono::milliseconds;
using std::chrono::minutes;
using std::chrono::seconds;

constexpr double kGuessedLensMm = 8;
constexpr int kSensorWidth = 2048, kSensorHeight = 1088;   // acA2000-165um
constexpr const char* kNames[2] = {"left", "right"};

constexpr milliseconds kPoll{500}, kPollRunning{200};
constexpr int kCells = 32;                   // across the full sensor's width
constexpr double kMaxSpeed = 0.1;            // rev/s: 1 ms of timing error is 1 px at 8 mm
constexpr double kMinConfidence = 0.5;
constexpr int kMinSamples = 25, kMinPerEdge = 3;
constexpr minutes kForgotten{3};             // a run nobody works on; it keeps the tracker from steering
constexpr double kWideEnough = 0.6;          // of the sensor's width, to see the lens' distortion

int Index(const std::string& camera) { return camera == "left" ? 0 : 1; }
bool KnownName(const std::string& camera, std::string* error) {
    if (camera == "left" || camera == "right") return true;
    *error = "no such camera";
    return false;
}

std::string Stamp(const std::string& path) {
    struct stat s{};
    if (path.empty() || ::stat(path.c_str(), &s) != 0) return "";
    return std::to_string(s.st_ino) + "/" + std::to_string(s.st_size) + "/" + std::to_string(s.st_mtim.tv_sec) + "." +
           std::to_string(s.st_mtim.tv_nsec);
}

}  // namespace

CalibrationService::CalibrationService(const CamerasConfig& config, StateStore& state)
    : config_(config), state_(state) {
    roles_[0].serial = config.left_serial;
    roles_[1].serial = config.right_serial;
    Step();
    thread_ = std::thread([this] { Loop(); });
}

CalibrationService::~CalibrationService() {
    {
        std::lock_guard<std::mutex> l(m_);
        stop_ = true;
        run_.reset();
    }
    cv_.notify_all();
    thread_.join();
    Step();
}

CameraModel CalibrationService::ModelFor(const std::string& camera) const {
    std::lock_guard<std::mutex> l(m_);
    return roles_[Index(camera)].model;
}

bool CalibrationService::SetCrosshair(const std::string& camera, double x, double y, std::string* error) {
    if (!KnownName(camera, error)) return false;
    std::lock_guard<std::mutex> l(m_);
    LookLocked(Index(camera));   // it may have been plugged in just now
    Role& r = roles_[Index(camera)];
    if (r.serial.empty()) {
        *error = "this camera has not been connected yet";
        return false;
    }
    if (!(x >= 0 && x <= r.model.width - 1 && y >= 0 && y <= r.model.height - 1)) {
        *error = "the crosshair must be inside the picture";
        return false;
    }
    r.model.crosshair = {x, y};
    r.unsaved_crosshair = r.model.crosshair;
    PublishLocked();
    wake_ = true;
    cv_.notify_all();
    return true;
}

bool CalibrationService::StartMotion(const std::string& camera, std::string* error) {
    if (!KnownName(camera, error)) return false;
    const SystemState s = state_.Get();
    const auto cam = std::find_if(s.vision.cameras.begin(), s.vision.cameras.end(),
                                  [&](const CameraStatus& c) { return c.name == camera; });
    if (cam == s.vision.cameras.end() || cam->state != CameraState::Streaming) {
        *error = "the camera is not running";
        return false;
    }
    if (s.motion.state == MotionState::Unavailable || s.motion.state == MotionState::OnLoan) {
        *error = "the motors are not available, so the position of the gimbal is not known";
        return false;
    }
    if (!s.motion.confirm_position.empty()) {
        *error = "confirm the position of the gimbal first";
        return false;
    }
    std::lock_guard<std::mutex> l(m_);
    if (run_) {
        *error = "a calibration is already running";
        return false;
    }
    run_.emplace();
    run_->role = Index(camera);
    run_->id = ++runs_;
    run_->serial = cam->serial;
    run_->upside_down = cam->upside_down;
    run_->last_seen = Clock::now();
    PublishLocked();
    LOG_INFO("calib") << camera << " camera: calibration by motion started";
    wake_ = true;
    cv_.notify_all();
    return true;
}

bool CalibrationService::FinishMotion(std::string* error) {
    std::lock_guard<std::mutex> l(m_);
    if (!run_) {
        *error = "no calibration is running";
        return false;
    }
    if (run_->solving) return true;
    const Coverage c = CoverageLocked();
    if (!c.enough) {
        *error = "not enough yet: " + GuideLocked(c);
        return false;
    }
    run_->solving = true;
    PublishLocked();
    wake_ = true;
    cv_.notify_all();
    return true;
}

void CalibrationService::CancelMotion() {
    std::lock_guard<std::mutex> l(m_);
    if (run_) EndRunLocked("calibration cancelled, nothing changed");
}

void CalibrationService::Observe(const Observation& o) {
    std::lock_guard<std::mutex> l(m_);
    if (!run_ || run_->solving || o.camera != kNames[run_->role]) return;
    const CameraModel& m = roles_[run_->role].model;
    if (!std::isfinite(o.gimbal.yaw) || !std::isfinite(o.gimbal.pitch) || !std::isfinite(o.gimbal.yaw_vel) ||
        !std::isfinite(o.gimbal.pitch_vel) ||
        !(o.pixel.x >= 0 && o.pixel.x < m.width && o.pixel.y >= 0 && o.pixel.y < m.height)) return;
    const Clock::time_point now = Clock::now();
    run_->last_seen = now;
    run_->last = o.pixel;
    if (!(o.confidence >= kMinConfidence)) {
        run_->trouble = "the tracker is not sure of this object: choose one that stands out more";
        return;
    }
    const auto speed = [](const Pose& p) { return std::hypot(p.yaw_vel, p.pitch_vel); };
    if (speed(o.gimbal) > kMaxSpeed) {
        run_->trouble = "too fast: move slowly, or stop for a moment here and there";
        return;
    }
    run_->last_good = now;
    // Near duplicates add nothing; the slower look is the better one.
    const double cell = m.width / static_cast<double>(kCells);
    const int key = static_cast<int>(o.pixel.y / cell) * kCells + static_cast<int>(o.pixel.x / cell);
    const auto [it, added] = run_->cells.try_emplace(key, MotionSample{o.gimbal, o.pixel});
    if (!added && speed(o.gimbal) < 0.7 * speed(it->second.gimbal)) it->second = {o.gimbal, o.pixel};
}

void CalibrationService::Loop() {
    std::unique_lock<std::mutex> l(m_);
    while (!stop_) {
        l.unlock();
        Step();
        l.lock();
        cv_.wait_for(l, run_ ? kPollRunning : kPoll, [&] { return stop_ || wake_; });
        wake_ = false;
    }
}

void CalibrationService::Step() {
    for (int i = 0; i < 2; ++i) UpdateRole(i);
    CheckRun();
    Solve();
    std::lock_guard<std::mutex> l(m_);
    PublishLocked();
}

// Which camera has this role now.
void CalibrationService::LookLocked(int i) {
    Role& r = roles_[i];
    const VisionStatus vision = state_.Get().vision;   // here, so that it can't be an old one
    for (const CameraStatus& c : vision.cameras) {
        if (c.name != kNames[i] || c.serial.empty()) continue;
        if (c.serial != r.serial) {
            r.unsaved_crosshair.reset();   // was meant for the other camera
            r.width = r.height = 0;
            r.serial = c.serial;
        }
        if (c.sensor_width > 0 && c.sensor_height > 0) {
            r.width = c.sensor_width;
            r.height = c.sensor_height;
        }
        r.roi = c.roi;
        if (r.unsaved_crosshair && r.upside_down && *r.upside_down != c.upside_down)
            r.unsaved_crosshair = Pixel{r.model.width - 1 - r.unsaved_crosshair->x, r.model.height - 1 - r.unsaved_crosshair->y};
        r.upside_down = c.upside_down;
    }
}

// What the camera's file says, and what is to be saved.
void CalibrationService::UpdateRole(int i) {
    std::string serial;
    int width = 0, height = 0;
    std::optional<Pixel> crosshair;
    std::optional<bool> upside_down;
    {
        std::lock_guard<std::mutex> l(m_);
        LookLocked(i);
        Role& r = roles_[i];
        serial = r.serial;
        width = r.width;
        height = r.height;
        upside_down = r.upside_down;
        crosshair = r.unsaved_crosshair;
        r.unsaved_crosshair.reset();
    }

    File& f = files_[i];
    bool changed = f.width != width || f.height != height || roles_[i].model.width == 0;
    std::vector<std::string> problems;
    if (serial != f.serial) {
        f = {};
        f.serial = serial;
        f.path = CalibrationPath(config_.calibration_dir, serial);
        f.stored.serial = serial;
        changed = true;
    }
    if (const std::string stamp = Stamp(f.path); stamp != f.stamp) {
        f.stamp = stamp;
        f.stored = LoadCalibration(f.path, &problems);
        f.foreign = !f.stored.serial.empty() && f.stored.serial != serial;
        if (f.foreign) {
            problems.push_back("is for camera " + f.stored.serial + ", not used");
            f.stored = {};
        }
        f.stored.serial = serial;
        if (!stamp.empty() && problems.empty()) LOG_INFO("calib") << kNames[i] << " camera: using " << f.path;
        changed = true;
    }
    // The camera's holder was turned since. Saved also when there is nothing else
    // to say: turret_calibrate then knows what its pictures are like.
    const bool turn = upside_down && *upside_down != f.stored.upside_down;
    if (!changed && !crosshair && !turn) return;

    CameraModel start = CameraModel::FromLens(width > 0 ? width : f.stored.width > 0 ? f.stored.width : kSensorWidth,
                                              height > 0 ? height : f.stored.height > 0 ? f.stored.height : kSensorHeight,
                                              config_.lens_mm > 0 ? config_.lens_mm : kGuessedLensMm, config_.pixel_um);
    if (config_.lens_mm <= 0) start.source = "guess";
    // Don't throw away lens data because of a typo in the size.
    const bool fits = f.stored.width == 0 || (f.stored.width == start.width && f.stored.height == start.height);
    if (turn) TurnCalibration(&f.stored, start.width, start.height);
    if (crosshair && fits) {
        f.stored.crosshair = crosshair;
        if (width > 0) { f.stored.width = width; f.stored.height = height; }
    }
    f.width = width;
    f.height = height;
    const CameraModel model = ApplyCalibration(start, f.stored, &problems);
    for (const std::string& p : problems) LOG_WARN("calib") << f.path << ": " << p;
    if (changed && f.stored.lens && config_.lens_mm > 0 && std::abs(model.fx / start.fx - 1) > 0.15)
        LOG_WARN("calib") << kNames[i] << " camera: calibrated with a focal length of "
                          << model.fx * config_.pixel_um / 1000 << " mm, but lens_mm is " << config_.lens_mm
                          << ". If the lens was changed, delete " << f.path;

    {
        std::lock_guard<std::mutex> l(m_);
        Role& r = roles_[i];
        r.model = model;
        if (crosshair) r.model.crosshair = *crosshair;
        if (r.unsaved_crosshair) r.model.crosshair = *r.unsaved_crosshair;   // set in the meantime
        PublishLocked();
    }
    // Last: a busy SD card can take seconds.
    std::string error;
    if (crosshair && !fits) error = f.path + " is for another sensor size; correct or delete it";
    else if (crosshair || (turn && !f.foreign)) Save(&f, &error);
    if (!error.empty()) LOG_WARN("calib") << (crosshair ? "crosshair" : "calibration") << " not saved: " << error;
}

bool CalibrationService::Save(File* f, std::string* error) {
    if (f->path.empty()) return true;   // nothing is to be saved
    if (f->foreign) {
        *error = f->path + " is for another camera; correct or delete it";
        return false;
    }
    const bool ok = SaveCalibration(f->path, f->stored, error);
    f->stamp = Stamp(f->path);
    return ok;
}

// Ends a run that cannot give a result any more.
void CalibrationService::CheckRun() {
    std::lock_guard<std::mutex> l(m_);
    if (!run_ || run_->solving) return;
    const SystemState s = state_.Get();   // not older than the start of the run
    const CameraStatus* cam = nullptr;
    for (const CameraStatus& c : s.vision.cameras) if (c.name == kNames[run_->role]) cam = &c;
    if (s.motion.state == MotionState::Unavailable || s.motion.state == MotionState::OnLoan ||
        !s.motion.confirm_position.empty())
        EndRunLocked("calibration stopped: the position of the gimbal was lost. Start again");
    else if (!cam || cam->state == CameraState::Absent || cam->serial != run_->serial)
        EndRunLocked("calibration stopped: the camera was disconnected. Start again");
    else if (cam->upside_down != run_->upside_down)
        EndRunLocked("calibration stopped: the picture was turned. Start again");
    else if (Clock::now() - run_->last_seen > kForgotten)
        EndRunLocked("calibration stopped: nothing was tracked for a long time");
}

void CalibrationService::Solve() {
    std::vector<MotionSample> samples;
    CameraModel start;
    uint64_t id = 0;
    int i = 0;
    {
        std::lock_guard<std::mutex> l(m_);
        if (!run_ || !run_->solving) return;
        for (const auto& [key, sample] : run_->cells) samples.push_back(sample);
        i = run_->role;
        id = run_->id;
        start = roles_[i].model;
    }
    File& f = files_[i];
    const bool keep_lens = start.source == "board";
    const MotionFit fit = SolveMotion(samples, start, keep_lens);

    std::string message;
    if (fit.ok) {
        char text[400];
        std::snprintf(text, sizeof text, "calibrated: focal length %.0f px (%.2f mm)%s, camera turned by %.1f degrees, "
                      "error %.1f px, %d looks", fit.model.fx, fit.model.fx * config_.pixel_um / 1000,
                      keep_lens ? " kept from the checkerboard" : "", fit.model.mount_roll, fit.rms_px, fit.used);
        message = text;
        if (!keep_lens && config_.lens_mm > 0) {
            const double off = fit.model.fx * config_.pixel_um / 1000 / config_.lens_mm - 1;
            if (std::abs(off) > 0.1)
                message += ". That doesn't fit the lens (" + std::to_string(std::lround(off * 100)) +
                           " %): was the object nearer than 10 m, or is lens_mm wrong?";
        }
        if (!keep_lens && !fit.edges_solved)
            message += ". Good for the middle of the picture; to include the edges, repeat with the full sensor preset, all the way out";
    } else {
        message = "calibration failed, nothing changed: " + fit.error;
    }
    {
        // Cancelled in the meantime: forget the result.
        std::lock_guard<std::mutex> l(m_);
        if (!run_ || run_->id != id) return;
        const bool use = fit.ok && roles_[i].serial == f.serial && f.stored.upside_down == run_->upside_down;
        if (use) {
            const Pixel crosshair = roles_[i].model.crosshair;
            roles_[i].model = fit.model;
            roles_[i].model.crosshair = crosshair;
        }
        EndRunLocked(message);
        if (!use) return;
    }
    if (!keep_lens) {
        LensCalibration lens;
        lens.fx = fit.model.fx;
        lens.fy = fit.model.fy;
        lens.cx = fit.model.cx;
        lens.cy = fit.model.cy;
        lens.distortion = fit.model.distortion;
        lens.source = "motion";
        lens.error_px = fit.rms_px;
        lens.date = Today();
        f.stored.lens = lens;
    }
    if (f.stored.width != fit.model.width || f.stored.height != fit.model.height) f.stored.crosshair.reset();
    f.stored.width = fit.model.width;
    f.stored.height = fit.model.height;
    f.stored.mount = MountCalibration{fit.model.mount_yaw, fit.model.mount_pitch, fit.model.mount_roll, Today()};
    std::string error;
    if (!Save(&f, &error)) {
        LOG_WARN("calib") << error << "; the calibration is lost when the service stops";
        std::lock_guard<std::mutex> l(m_);
        message_ += ". It could not be saved: " + error;
    }
}

CalibrationService::Coverage CalibrationService::CoverageLocked() const {
    Coverage c;
    const Role& r = roles_[run_->role];
    RoiStatus roi = r.roi;
    if (roi.width <= 0 || roi.height <= 0) roi = {r.model.width, r.model.height, 0, 0};
    for (const auto& [key, s] : run_->cells) {
        const int col = std::clamp(static_cast<int>(3 * (s.pixel.x - roi.offset_x) / roi.width), 0, 2);
        const int row = std::clamp(static_cast<int>(3 * (s.pixel.y - roi.offset_y) / roi.height), 0, 2);
        ++c.count[row][col];
        ++c.samples;
    }
    int rows[3] = {}, cols[3] = {};
    for (int y = 0; y < 3; ++y)
        for (int x = 0; x < 3; ++x) {
            c.parts += c.count[y][x] > 0;
            rows[y] += c.count[y][x];
            cols[x] += c.count[y][x];
        }
    c.enough = c.samples >= kMinSamples && std::min({rows[0], rows[2], cols[0], cols[2]}) >= kMinPerEdge;
    return c;
}

// What the operator should do next.
std::string CalibrationService::GuideLocked(const Coverage& c) const {
    if (run_->solving) return "calculating";
    const Clock::time_point now = Clock::now();
    if (c.samples == 0 && run_->trouble.empty())
        return "click a still object that is 10 m away or more, then move the gimbal by hand";
    if (now - run_->last_seen > seconds(2)) return "the object is not tracked any more: click the same one again";
    if (now - run_->last_good > seconds(1)) return run_->trouble;

    const Role& r = roles_[run_->role];
    RoiStatus roi = r.roi;
    if (roi.width <= 0 || roi.height <= 0) roi = {r.model.width, r.model.height, 0, 0};
    // The nearest part of the picture where the object hasn't been.
    int row = -1, col = -1;
    double best = 1e18, dx = 0, dy = 0;
    for (int y = 0; y < 3; ++y)
        for (int x = 0; x < 3; ++x) {
            const double ex = roi.offset_x + roi.width * (x + 0.5) / 3 - run_->last.x;
            const double ey = roi.offset_y + roi.height * (y + 0.5) / 3 - run_->last.y;
            if (c.count[y][x] > 0 || std::hypot(ex, ey) >= best) continue;
            best = std::hypot(ex, ey);
            row = y; col = x; dx = ex; dy = ey;
        }
    if (row < 0) {
        if (!c.enough) return "keep moving, through all of the picture";
        std::string done = "enough: finish now";
        if (r.model.source != "board" && roi.width < kWideEnough * r.model.width)
            done += ". (Only the full sensor preset shows the distortion of the lens at the edges)";
        return done;
    }
    static constexpr const char* kRows[3] = {"upper", "middle", "lower"};
    static constexpr const char* kCols[3] = {"left", "middle", "right"};
    const std::string part = row == 1 && col == 1 ? "middle" : std::string(kRows[row]) + " " + kCols[col];
    // The object goes the other way than the camera.
    std::string way;
    if (std::abs(dx) > roi.width / 6.0) way = dx < 0 ? "right" : "left";
    if (std::abs(dy) > roi.height / 6.0) way += std::string(way.empty() ? "" : " and ") + (dy < 0 ? "down" : "up");
    if (way.empty()) way = dx < 0 ? "a little right" : "a little left";
    return "move further " + way + ", until the object is in the " + part + " part of the picture (" +
           std::to_string(c.parts) + " of 9 parts seen)" + (c.enough ? ". You can finish now, but more is better" : "");
}

void CalibrationService::EndRunLocked(const std::string& message) {
    LOG_INFO("calib") << kNames[run_->role] << " camera: " << message;
    run_.reset();
    message_ = message;
    PublishLocked();
}

void CalibrationService::PublishLocked() {
    CalibrationStatus s;
    for (int i = 0; i < 2; ++i) s.cameras.push_back(ToGeometry(kNames[i], roles_[i].model));
    s.message = message_;
    if (run_) {
        const Coverage c = CoverageLocked();
        s.running = kNames[run_->role];
        s.samples = c.samples;
        s.message = GuideLocked(c);
        double lo[2] = {1e9, 1e9}, hi[2] = {-1e9, -1e9};
        for (const auto& [key, m] : run_->cells) {
            lo[0] = std::min(lo[0], m.gimbal.yaw); hi[0] = std::max(hi[0], m.gimbal.yaw);
            lo[1] = std::min(lo[1], m.gimbal.pitch); hi[1] = std::max(hi[1], m.gimbal.pitch);
        }
        if (c.samples > 0) { s.yaw_range = hi[0] - lo[0]; s.pitch_range = hi[1] - lo[1]; }
    }
    state_.SetCalibration(std::move(s));
}

}  // namespace turret
