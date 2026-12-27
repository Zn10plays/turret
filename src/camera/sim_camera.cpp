#include "turret/camera/sim_camera.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace turret::camera {

using Clock = std::chrono::steady_clock;

// ---------------------------------------------------------------------
// SimWorld
// ---------------------------------------------------------------------

SimWorld::SimWorld(int count) {
    for (int i = 1; i <= count; ++i) Plug("SIM-" + std::to_string(i));
}

void SimWorld::Plug(const std::string& serial) {
    std::lock_guard<std::mutex> lock(mutex_);
    Device& d = devices_[serial];
    if (d.plugged) return;
    d.plugged = true;
    d.in_use = false;
    ++d.plug_generation;
}

void SimWorld::Unplug(const std::string& serial) {
    std::lock_guard<std::mutex> lock(mutex_);
    devices_[serial].plugged = false;
    cv_.notify_all();
}

void SimWorld::SetFailOpen(const std::string& serial, bool fail) {
    std::lock_guard<std::mutex> lock(mutex_);
    devices_[serial].fail_open = fail;
}

void SimWorld::SetStalled(const std::string& serial, bool stalled) {
    std::lock_guard<std::mutex> lock(mutex_);
    devices_[serial].stalled = stalled;
}

void SimWorld::SetCableWired(bool wired) {
    std::lock_guard<std::mutex> lock(mutex_);
    cable_ = wired;
}

void SimWorld::SetRateCap(double hz) {
    std::lock_guard<std::mutex> lock(mutex_);
    rate_cap_ = hz;
}

void SimWorld::SetScene(std::shared_ptr<const SimScene> scene, std::function<std::optional<Pose>()> pose) {
    std::lock_guard<std::mutex> lock(mutex_);
    scene_ = std::move(scene);
    pose_ = std::move(pose);
}

std::vector<CameraInfo> SimWorld::List() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<CameraInfo> out;
    for (const auto& [serial, d] : devices_) {
        if (d.plugged) out.push_back({serial, "Simulated 2048x1088", "turret", "Sim", ""});
    }
    return out;
}

int SimWorld::open_count(const std::string& serial) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = devices_.find(serial);
    return it == devices_.end() ? 0 : it->second.opens;
}

bool SimWorld::in_use(const std::string& serial) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = devices_.find(serial);
    return it != devices_.end() && it->second.in_use;
}

// ---------------------------------------------------------------------
// Image buffers and content
// ---------------------------------------------------------------------

// A fixed set of buffers like a real driver: when users hold them all, frames
// are lost.
struct SimCamera::Pool : std::enable_shared_from_this<SimCamera::Pool> {
    struct Lease {
        Lease(std::shared_ptr<Pool> p, std::vector<uint8_t> b) : pool(std::move(p)), bytes(std::move(b)) {}
        ~Lease() {
            std::lock_guard<std::mutex> lock(pool->mutex);
            pool->free.push_back(std::move(bytes));
        }
        Lease(const Lease&) = delete;
        std::shared_ptr<Pool> pool;
        std::vector<uint8_t> bytes;
    };

    explicit Pool(int count) : free(static_cast<size_t>(std::max(count, 1))) {}
    std::shared_ptr<Lease> Take(size_t size) {
        std::vector<uint8_t> b;
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (free.empty()) return nullptr;
            b = std::move(free.back());
            free.pop_back();
        }
        b.resize(size);
        return std::make_shared<Lease>(shared_from_this(), std::move(b));
    }

    std::mutex mutex;
    std::vector<std::vector<uint8_t>> free;
};

// Draws from two tables that are only rebuilt when the brightness changes.
struct SimCamera::Painter {
    static constexpr int kRadius = 140, kSide = 2 * kRadius + 1;
    static constexpr size_t kNoise = 1 << 16;
    std::vector<uint8_t> noise = std::vector<uint8_t>(kNoise + SimWorld::kWidth);
    std::vector<uint8_t> moon = std::vector<uint8_t>(kSide * kSide);
    double brightness = -1;
    uint32_t rng = 2463534242u;

    uint32_t Random() {
        rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
        return rng;
    }

    void SetBrightness(double b) {
        if (b == brightness) return;
        brightness = b;
        auto clip = [](double v) { return static_cast<uint8_t>(std::clamp(v, 0.0, 255.0)); };
        for (auto& p : noise) p = clip(4 + 6 * b + (Random() % 8));
        struct Crater { double x, y, r; };
        const Crater craters[] = {{-0.35, -0.3, 0.22}, {0.3, -0.1, 0.16}, {0.05, 0.42, 0.25}, {-0.45, 0.3, 0.1}, {0.5, 0.45, 0.08}};
        for (int y = 0; y < kSide; ++y) {
            for (int x = 0; x < kSide; ++x) {
                const double u = double(x - kRadius) / kRadius, v = double(y - kRadius) / kRadius;
                const double r2 = std::min(1.0, u * u + v * v);
                double level = 110 + 50 * std::sqrt(1 - r2);
                for (const auto& c : craters) if (std::hypot(u - c.x, v - c.y) < c.r) level *= 0.75;
                moon[y * kSide + x] = clip(level * b + (Random() % 6));
            }
        }
    }

    void Paint(uint8_t* out, const Roi& roi, double seconds) {
        for (int y = 0; y < roi.height; ++y) {
            std::memcpy(out + size_t(y) * roi.width, &noise[Random() % kNoise], roi.width);
        }
        // Moon centre in ROI coordinates.
        const int cx = SimWorld::kWidth / 2 + int(300 * std::sin(seconds * 0.15)) - roi.offset_x;
        const int cy = SimWorld::kHeight / 2 + int(150 * std::sin(seconds * 0.11)) - roi.offset_y;
        for (int dy = -kRadius; dy <= kRadius; ++dy) {
            const int y = cy + dy;
            if (y < 0 || y >= roi.height) continue;
            const int half = int(std::sqrt(double(kRadius * kRadius - dy * dy)));
            const int x0 = std::max(cx - half, 0), x1 = std::min(cx + half + 1, roi.width);
            if (x1 <= x0) continue;
            std::memcpy(out + size_t(y) * roi.width + x0,
                        &moon[size_t(dy + kRadius) * kSide + (x0 - cx + kRadius)], x1 - x0);
        }
    }
};

// ---------------------------------------------------------------------
// SimCamera
// ---------------------------------------------------------------------

SimCamera::SimCamera(std::shared_ptr<SimWorld> world, CameraConfig config)
    : world_(std::move(world)), config_(std::move(config)) {}

SimCamera::~SimCamera() { Close(); }

bool SimCamera::Fail(const std::string& what) {
    std::lock_guard<std::mutex> lock(mutex_);
    error_ = what;
    return false;
}

std::string SimCamera::last_error() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return error_;
}

CameraConfig SimCamera::config() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return config_;
}

bool SimCamera::Open() {
    std::lock_guard<std::recursive_mutex> life(lifecycle_);
    if (open_) return true;
    const std::string serial = config().serial;
    std::lock_guard<std::mutex> lock(world_->mutex_);
    const auto it = world_->devices_.find(serial);
    if (it == world_->devices_.end() || !it->second.plugged) return Fail("camera not found");
    SimWorld::Device& d = it->second;
    if (d.fail_open) return Fail("simulated open failure");
    if (d.in_use) return Fail("camera is in use");
    d.in_use = true;
    ++d.opens;
    plug_generation_ = d.plug_generation;
    removed_ = false;
    open_ = true;
    return true;
}

void SimCamera::Close() {
    if (thread_id_ == std::this_thread::get_id()) { Stop(); return; }
    std::lock_guard<std::recursive_mutex> life(lifecycle_);
    Stop();
    if (!open_) return;
    ledger_.WaitAllReleased(std::chrono::seconds(1));
    open_ = false;
    const std::string serial = config().serial;
    std::lock_guard<std::mutex> lock(world_->mutex_);
    SimWorld::Device& d = world_->devices_[serial];
    if (d.plug_generation == plug_generation_) d.in_use = false;
}

bool SimCamera::IsRemoved() const {
    if (removed_) return true;
    if (!open_) return false;
    const std::string serial = config().serial;
    std::lock_guard<std::mutex> lock(world_->mutex_);
    const SimWorld::Device& d = world_->devices_[serial];
    return !d.plugged || d.plug_generation != plug_generation_;
}

CameraLimits SimCamera::limits() const {
    CameraLimits l;
    l.width_max = SimWorld::kWidth;
    l.height_max = SimWorld::kHeight;
    l.width_min = l.width_inc = l.offset_x_inc = 16;
    l.height_min = l.height_inc = l.offset_y_inc = 2;
    return l;
}

bool SimCamera::Configure(const CameraConfig& config) {
    std::lock_guard<std::recursive_mutex> life(lifecycle_);
    if (!open_) return Fail("not open");
    if (grabbing_) return Fail("stop grabbing first");
    std::lock_guard<std::mutex> lock(mutex_);
    const std::string serial = config_.serial;
    const double gain = config_.gain_db;
    config_ = config;
    config_.serial = serial;
    config_.pixel_format = "Mono8";
    if (config_.gain_db < 0) config_.gain_db = std::max(gain, 0.0);
    config_.roi = FitRoi(config.roi, limits());
    return true;
}

bool SimCamera::Start(FrameCallback callback) {
    if (thread_id_ == std::this_thread::get_id()) return false;
    std::lock_guard<std::recursive_mutex> life(lifecycle_);
    if (!open_ || grabbing_) return false;
    Stop();
    callback_ = std::move(callback);
    stop_ = false;
    grabbing_ = true;
    thread_ = std::thread(&SimCamera::Loop, this);
    return true;
}

void SimCamera::Stop() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    cv_.notify_all();
    if (thread_id_ == std::this_thread::get_id()) return;
    std::lock_guard<std::recursive_mutex> life(lifecycle_);
    stop_ = true;
    if (thread_.joinable()) thread_.join();
}

bool SimCamera::SetRoiOffset(int x, int y) {
    if (!open_) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    Roi r = config_.roi;
    r.offset_x = x;
    r.offset_y = y;
    config_.roi = FitRoi(r, limits());
    return true;
}

bool SimCamera::SetExposure(double us) {
    if (!open_) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    config_.exposure_us = us;
    return true;
}

bool SimCamera::SetGain(double db) {
    if (!open_) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    config_.gain_db = db;
    return true;
}

bool SimCamera::SoftwareTrigger() {
    if (!grabbing_) return false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        ++triggers_;
    }
    cv_.notify_all();
    return true;
}

CameraInfo SimCamera::info() const {
    if (!open_) return {};
    return {config().serial, "Simulated 2048x1088", "turret", "Sim", ""};
}

double SimCamera::ResultingFrameRate() const {
    const CameraConfig c = config();
    double cap;
    {
        std::lock_guard<std::mutex> lock(world_->mutex_);
        cap = world_->rate_cap_;
    }
    // Read-out and exposure limits fitted to the real camera's measurements
    // (docs/hardware.md): 169 fps full frame, 376 at 480 rows, 484 at 2 ms.
    const int rows = c.roi.height > 0 ? c.roi.height : SimWorld::kHeight;
    double hz = std::min({cap, 1e6 / (75.0 + 5.37 * rows), 1e6 / (65.0 + c.exposure_us)});
    if (c.frame_rate_hz > 0 && c.trigger == TriggerMode::FreeRun) hz = std::min(hz, c.frame_rate_hz);
    return hz;
}

CameraReadings SimCamera::Readings() const {
    const CameraConfig c = config();
    return {c.exposure_us, std::max(c.gain_db, 0.0), ResultingFrameRate()};
}

// Wait until the next image starts. False: nothing yet, check for stop/removal
// and call again.
bool SimCamera::WaitForExposure(Clock::time_point* next, uint64_t* pulse) {
    constexpr auto kSlice = std::chrono::milliseconds(50);
    const auto period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / std::max(ResultingFrameRate(), 0.01)));
    const auto now = Clock::now();
    const TriggerMode mode = config().trigger;
    if (mode == TriggerMode::Hardware) {
        std::unique_lock<std::mutex> lock(world_->mutex_);
        if (!world_->cv_.wait_for(lock, kSlice, [&] { return world_->pulses_ != *pulse; })) return false;
        *pulse = world_->pulses_;
        return true;
    }
    std::unique_lock<std::mutex> lock(mutex_);
    // The sensor is still busy with the previous image.
    if (cv_.wait_until(lock, std::min(*next, now + kSlice), [&] { return stop_.load(); })) return false;
    if (Clock::now() < *next) return false;
    if (mode == TriggerMode::Software) {
        if (!cv_.wait_for(lock, kSlice, [&] { return stop_ || triggers_ != 0; }) || stop_) return false;
        triggers_ = 0;
        *next = Clock::now() + period;
    } else {
        *next += period;
        if (*next < Clock::now()) *next = Clock::now();
    }
    return true;
}

void SimCamera::Loop() {
    thread_id_ = std::this_thread::get_id();
    const CameraConfig start = config();
    auto pool = std::make_shared<Pool>(start.buffer_count);
    Painter painter;
    uint64_t number = 0, pulse = 0;
    std::shared_ptr<const SimScene> scene;
    std::function<std::optional<Pose>()> gimbal;
    Pose pose;
    {
        std::lock_guard<std::mutex> lock(world_->mutex_);
        scene = world_->scene_;
        gimbal = world_->pose_;
        pulse = world_->pulses_;
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        triggers_ = 0;
    }
    auto next = Clock::now();
    while (!stop_) {
        if (IsRemoved()) { removed_ = true; break; }
        if (!WaitForExposure(&next, &pulse)) continue;
        {
            std::lock_guard<std::mutex> lock(world_->mutex_);
            if (world_->devices_[start.serial].stalled) continue;
            if (!start.strobe_line.empty() && world_->cable_) {
                ++world_->pulses_;
                world_->cv_.notify_all();
            }
        }
        const auto taken = Clock::now();
        if (gimbal) pose = gimbal().value_or(pose);
        const CameraConfig c = config();
        const Roi roi = c.roi;
        ++number;
        auto buffer = pool->Take(size_t(roi.width) * roi.height);
        if (!buffer) continue;  // all held by users: a lost frame

        const double light = c.auto_exposure ? 1.0 : c.exposure_us / 2000.0 * std::pow(10.0, std::max(c.gain_db, 0.0) / 20.0);
        const double seconds = std::chrono::duration<double>(taken.time_since_epoch()).count();
        if (scene) {
            scene->Paint(buffer->bytes.data(), roi, {pose.yaw, pose.pitch}, seconds, light);
        } else {
            painter.SetBrightness(light);
            painter.Paint(buffer->bytes.data(), roi, seconds);
        }

        Frame f;
        f.data = buffer->bytes.data();
        f.size = buffer->bytes.size();
        f.width = roi.width;
        f.height = roi.height;
        f.offset_x = roi.offset_x;
        f.offset_y = roi.offset_y;
        f.stride = static_cast<size_t>(roi.width);
        f.pixel_format = c.pixel_format;
        f.device_timestamp = static_cast<uint64_t>(taken.time_since_epoch().count());
        f.frame_number = number;
        f.host_time = Clock::now();
        f.exposure_time = taken;
        f.camera_name = start.name;
        f.owner = ledger_.Track(std::move(buffer));
        if (callback_) callback_(f);
    }
    grabbing_ = false;
    thread_id_ = std::thread::id();
}

}  // namespace turret::camera
