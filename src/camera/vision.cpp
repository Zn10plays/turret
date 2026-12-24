#include "turret/camera/vision.h"

#include <iostream>
#include <vector>

#include "turret/camera/basler_camera.h"

namespace turret::camera {

const char* ToString(CameraRole role) {
    return role == CameraRole::Left ? "left" : "right";
}

const char* ToString(VisionMode mode) {
    switch (mode) {
        case VisionMode::Stereo: return "stereo";
        case VisionMode::MonoLeft: return "mono-left";
        case VisionMode::MonoRight: return "mono-right";
    }
    return "?";
}

namespace {

// Pick a serial for a role: the configured one if present, otherwise (when
// unconfigured) the first device nobody has claimed. Empty = not available.
std::string Resolve(const std::string& wanted, const std::vector<CameraInfo>& devices,
                    const std::string& claimed) {
    for (const auto& d : devices) {
        if (wanted.empty() ? d.serial != claimed : d.serial == wanted) return d.serial;
    }
    return {};
}

}  // namespace

std::unique_ptr<Vision> Vision::Open(const StereoConfig& config) {
    if (!BaslerCamera::Available()) {
        std::cout << "[Vision] built without pylon SDK - cameras disabled\n";
        return nullptr;
    }
    const auto devices = BaslerCamera::ListDevices();
    std::cout << "[Vision] " << devices.size() << " Basler camera(s) found\n";
    for (const auto& d : devices) {
        std::cout << "         " << d.model << " s/n " << d.serial << " (" << d.device_class << ")\n";
    }

    const std::string right = Resolve(config.right.serial, devices, "");
    const std::string left = Resolve(config.left.serial, devices, right);
    if (!config.right.serial.empty() && right.empty()) {
        std::cout << "[Vision] right camera s/n " << config.right.serial << " not connected\n";
    }
    if (!config.left.serial.empty() && left.empty()) {
        std::cout << "[Vision] left camera s/n " << config.left.serial << " not connected\n";
    }

    std::unique_ptr<Vision> v(new Vision());
    if (!left.empty() && !right.empty()) {
        StereoConfig sc = config;
        sc.left.serial = left;
        sc.right.serial = right;
        v->mode_ = VisionMode::Stereo;
        v->stereo_ = StereoRig::CreateBasler(sc);
        if (!v->stereo_->Open()) {
            std::cerr << "[Vision] failed to open stereo rig - cameras disabled\n";
            return nullptr;
        }
    } else if (!left.empty() || !right.empty()) {
        const bool is_right = !right.empty();
        CameraConfig c = is_right ? config.right : config.left;
        c.serial = is_right ? right : left;
        // A lone camera just free-runs; no sync lines involved.
        c.trigger = TriggerMode::FreeRun;
        c.strobe_line.clear();
        v->mode_ = is_right ? VisionMode::MonoRight : VisionMode::MonoLeft;
        v->mono_ = std::make_unique<BaslerCamera>(c);
        if (!v->mono_->Open() || !v->mono_->Configure(c)) {
            std::cerr << "[Vision] failed to open " << c.name << " camera - cameras disabled\n";
            return nullptr;
        }
    } else {
        std::cout << "[Vision] no cameras - disabled\n";
        return nullptr;
    }
    std::cout << "[Vision] mode: " << ToString(v->mode_) << "\n";
    return v;
}

Vision::~Vision() { Close(); }

void Vision::CountFrame() {
    std::lock_guard<std::mutex> lock(rate_mutex_);
    ++window_frames_;
    const auto now = std::chrono::steady_clock::now();
    const double s = std::chrono::duration<double>(now - window_start_).count();
    if (s >= 1.0) {
        rate_hz_ = window_frames_ / s;
        window_frames_ = 0;
        window_start_ = now;
    }
}

bool Vision::Start(StereoCallback on_stereo, MonoCallback on_mono) {
    {
        std::lock_guard<std::mutex> lock(rate_mutex_);
        window_frames_ = 0;
        rate_hz_ = 0.0;
        window_start_ = std::chrono::steady_clock::now();
    }

    if (stereo_) {
        return stereo_->Start([this, cb = std::move(on_stereo)](const StereoFrame& p) {
            CountFrame();
            if (cb) cb(p);
        });
    }
    const CameraRole role =
        mode_ == VisionMode::MonoLeft ? CameraRole::Left : CameraRole::Right;
    return mono_->Start([this, role, cb = std::move(on_mono)](const Frame& f) {
        CountFrame();
        if (cb) cb(role, f);
    });
}

void Vision::Stop() {
    if (stereo_) stereo_->Stop();
    if (mono_) mono_->Stop();
    std::lock_guard<std::mutex> lock(rate_mutex_);
    rate_hz_ = 0.0;
}

void Vision::Close() {
    if (stereo_) stereo_->Close();
    if (mono_) mono_->Close();
}

bool Vision::IsRunning() const {
    return stereo_ ? stereo_->IsRunning() : (mono_ && mono_->IsGrabbing());
}

bool Vision::MoveRoi(int offset_x, int offset_y) {
    return stereo_ ? stereo_->MoveRoi(offset_x, offset_y) : mono_->SetRoiOffset(offset_x, offset_y);
}

Roi Vision::roi() const {
    return stereo_ ? stereo_->left().config().roi : mono_->config().roi;
}

double Vision::rate_hz() const {
    std::lock_guard<std::mutex> lock(rate_mutex_);
    return rate_hz_;
}

}  // namespace turret::camera
