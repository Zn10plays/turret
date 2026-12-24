#include "turret/camera/stereo_rig.h"

#include <algorithm>
#include <cmath>
#include <iostream>

#include "turret/camera/basler_camera.h"

namespace turret::camera {

namespace {
constexpr size_t kMaxQueue = 8;

double MsBetween(std::chrono::steady_clock::time_point a,
                 std::chrono::steady_clock::time_point b) {
    return std::chrono::duration<double, std::milli>(a - b).count();
}
}  // namespace

const char* ToString(StereoSync sync) {
    switch (sync) {
        case StereoSync::FreeRun: return "free-run";
        case StereoSync::Software: return "software";
        case StereoSync::External: return "external";
        case StereoSync::MasterSlave: return "master/slave";
    }
    return "?";
}

StereoRig::StereoRig(std::unique_ptr<Camera> left, std::unique_ptr<Camera> right,
                     StereoConfig config)
    : left_(std::move(left)), right_(std::move(right)), config_(std::move(config)) {}

StereoRig::~StereoRig() { Close(); }

std::unique_ptr<StereoRig> StereoRig::CreateBasler(const StereoConfig& config) {
    return std::make_unique<StereoRig>(std::make_unique<BaslerCamera>(config.left),
                                       std::make_unique<BaslerCamera>(config.right),
                                       config);
}

void StereoRig::ApplySync() {
    CameraConfig& l = config_.left;
    CameraConfig& r = config_.right;

    // Identical geometry on both sides.
    r.pixel_format = l.pixel_format;
    r.roi = l.roi;
    r.binning_h = l.binning_h;
    r.binning_v = l.binning_v;
    l.strobe_line.clear();
    r.strobe_line.clear();

    switch (config_.sync) {
        case StereoSync::FreeRun:
            l.trigger = r.trigger = TriggerMode::FreeRun;
            break;
        case StereoSync::Software:
            l.trigger = r.trigger = TriggerMode::Software;
            break;
        case StereoSync::External:
            l.trigger = r.trigger = TriggerMode::Hardware;
            l.trigger_line = r.trigger_line = config_.external_input_line;
            break;
        case StereoSync::MasterSlave:
            l.trigger = TriggerMode::FreeRun;
            l.strobe_line = config_.master_output_line;
            r.trigger = TriggerMode::Hardware;
            r.trigger_line = config_.slave_input_line;
            r.frame_rate_hz = 0.0;
            break;
    }
}

bool StereoRig::Open() {
    ApplySync();
    if (!left_->Open() || !right_->Open()) return false;
    if (!left_->Configure(config_.left) || !right_->Configure(config_.right)) return false;
    std::cout << "[Stereo] open, sync " << ToString(config_.sync) << ", left max "
              << left_->ResultingFrameRate() << " fps, right max "
              << right_->ResultingFrameRate() << " fps\n";
    return true;
}

double StereoRig::ComputeToleranceMs() const {
    if (config_.pair_tolerance_ms > 0) return config_.pair_tolerance_ms;
    double rate = std::min(left_->ResultingFrameRate(), right_->ResultingFrameRate());
    if (config_.sync == StereoSync::Software && config_.software_trigger_hz > 0) {
        rate = std::min(rate > 0 ? rate : config_.software_trigger_hz, config_.software_trigger_hz);
    }
    if (rate <= 0) return 10.0;
    // Under half a frame period so neighbouring frames can't be confused.
    return std::min(0.45 * 1000.0 / rate, 20.0);
}

bool StereoRig::Start(StereoCallback callback) {
    if (running_) return false;
    callback_ = std::move(callback);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        left_queue_.clear();
        right_queue_.clear();
        stats_ = {};
        rate_window_start_ = std::chrono::steady_clock::now();
        rate_window_pairs_ = 0;
    }
    tolerance_ms_ = ComputeToleranceMs();

    // Slave/right first so it is armed before the master produces pulses.
    if (!right_->Start([this](const Frame& f) { OnFrame(false, f); })) return false;
    if (!left_->Start([this](const Frame& f) { OnFrame(true, f); })) {
        right_->Stop();
        return false;
    }
    running_ = true;
    if (config_.sync == StereoSync::Software) {
        trigger_thread_ = std::thread(&StereoRig::TriggerLoop, this);
    }
    std::cout << "[Stereo] streaming, pair tolerance " << tolerance_ms_ << " ms\n";
    return true;
}

void StereoRig::Stop() {
    running_ = false;
    pair_cv_.notify_all();
    if (trigger_thread_.joinable()) trigger_thread_.join();
    left_->Stop();
    right_->Stop();
    std::lock_guard<std::mutex> lock(mutex_);
    left_queue_.clear();
    right_queue_.clear();
}

void StereoRig::Close() {
    Stop();
    left_->Close();
    right_->Close();
}

void StereoRig::TriggerLoop() {
    using clock = std::chrono::steady_clock;
    const bool paced = config_.software_trigger_hz > 0;
    const auto period = paced ? std::chrono::duration_cast<clock::duration>(
                                    std::chrono::duration<double>(1.0 / config_.software_trigger_hz))
                              : clock::duration::zero();
    auto next = clock::now();

    while (running_) {
        uint64_t before;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            before = stats_.pairs;
        }
        left_->SoftwareTrigger();
        right_->SoftwareTrigger();

        if (paced) {
            next += period;
            std::this_thread::sleep_until(next);
        } else {
            // As fast as possible: wait for this pair (or time out and refire).
            std::unique_lock<std::mutex> lock(mutex_);
            pair_cv_.wait_for(lock, std::chrono::milliseconds(200),
                              [&] { return !running_ || stats_.pairs != before; });
        }
    }
}

void StereoRig::OnFrame(bool is_left, const Frame& frame) {
    StereoFrame pair;
    bool matched = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto& mine = is_left ? left_queue_ : right_queue_;
        auto& other = is_left ? right_queue_ : left_queue_;
        uint64_t& dropped_mine = is_left ? stats_.dropped_left : stats_.dropped_right;
        uint64_t& dropped_other = is_left ? stats_.dropped_right : stats_.dropped_left;

        // Best match on the other side by arrival time.
        size_t best = other.size();
        double best_dt = 1e9;
        for (size_t i = 0; i < other.size(); ++i) {
            const double dt = std::abs(MsBetween(frame.host_time, other[i].host_time));
            if (dt < best_dt) { best_dt = dt; best = i; }
        }

        if (best < other.size() && best_dt <= tolerance_ms_) {
            const Frame& o = other[best];
            pair.left = is_left ? frame : o;
            pair.right = is_left ? o : frame;
            pair.skew_ms = best_dt;
            pair.pair_number = stats_.pairs++;
            dropped_other += best;  // older, never-matched frames
            other.erase(other.begin(), other.begin() + best + 1);
            dropped_mine += mine.size();
            mine.clear();
            matched = true;

            // Pair rate over ~1 s windows.
            ++rate_window_pairs_;
            const auto now = std::chrono::steady_clock::now();
            const double win_ms = MsBetween(now, rate_window_start_);
            if (win_ms >= 1000.0) {
                stats_.pair_rate_hz = rate_window_pairs_ * 1000.0 / win_ms;
                rate_window_pairs_ = 0;
                rate_window_start_ = now;
            }
        } else {
            // Frames on the other side older than this one minus tolerance
            // can never be matched any more.
            while (!other.empty() &&
                   MsBetween(frame.host_time, other.front().host_time) > tolerance_ms_) {
                other.pop_front();
                ++dropped_other;
            }
            mine.push_back(frame);
            while (mine.size() > kMaxQueue) {
                mine.pop_front();
                ++dropped_mine;
            }
        }
    }

    if (matched) {
        pair_cv_.notify_all();
        if (callback_) callback_(pair);
    }
}

bool StereoRig::SetRoi(const Roi& roi) {
    const bool was_running = running_;
    StereoCallback cb = callback_;
    if (was_running) Stop();

    config_.left.roi = roi;
    config_.right.roi = roi;
    bool ok = left_->Configure(config_.left) && right_->Configure(config_.right);
    if (was_running) ok = Start(std::move(cb)) && ok;
    return ok;
}

bool StereoRig::MoveRoi(int offset_x, int offset_y) {
    const bool ok = left_->SetRoiOffset(offset_x, offset_y) &
                    right_->SetRoiOffset(offset_x, offset_y);
    if (ok) {
        config_.left.roi.offset_x = config_.right.roi.offset_x = offset_x;
        config_.left.roi.offset_y = config_.right.roi.offset_y = offset_y;
    }
    return ok;
}

bool StereoRig::SetExposure(double exposure_us) {
    const bool ok = left_->SetExposure(exposure_us) & right_->SetExposure(exposure_us);
    if (ok) config_.left.exposure_us = config_.right.exposure_us = exposure_us;
    return ok;
}

StereoStats StereoRig::stats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
}

}  // namespace turret::camera
