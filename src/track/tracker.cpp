#include "turret/track/tracker.h"

#include <algorithm>
#include <cmath>

#include "turret/core/log.h"

namespace turret {
namespace {

using std::chrono::milliseconds;

constexpr auto kPublishEvery = milliseconds(50);
constexpr auto kNoPose = milliseconds(100);      // gaps in the gimbal's position up to this are skipped
constexpr auto kNoFrames = std::chrono::seconds(1);
constexpr const char* kCalibrating = "only watching: move the gimbal by hand to calibrate";
constexpr double kSteep = 0.22;                  // rev; near straight up the yaw axis can't follow
constexpr double kCrosshairMargin = 16;          // pixels from the edge of the picture
constexpr double kUnreached = 0.007;             // rev; the gimbal stops 0.01 before its travel limits

double Seconds(std::chrono::steady_clock::duration d) { return std::chrono::duration<double>(d).count(); }

}  // namespace

Tracker::Tracker(const TrackConfig& config, Deps deps)
    : config_(config), deps_(std::move(deps)),
      dry_(std::chrono::duration_cast<Clock::duration>(
          std::chrono::duration<double, std::milli>(std::max(config.coast_ms, 100.0)))),
      follower_(config) {
    status_.enabled = config_.enabled;
    if (deps_.state) deps_.state->SetTrack(status_);
}

Tracker::~Tracker() { Stop(); }

void Tracker::Start() {
    std::lock_guard<std::mutex> l(m_);
    if (!config_.enabled || running_ || stopping_ || !deps_.cameras) return;
    running_ = true;
    left_ = deps_.cameras->Subscribe(
        "tracker left", [this](const camera::FrameSet& s) { OnFrame("left", s.left); }, config_.max_fps, camera::FrameTopic::Left);
    right_ = deps_.cameras->Subscribe(
        "tracker right", [this](const camera::FrameSet& s) { OnFrame("right", s.right); }, config_.max_fps, camera::FrameTopic::Right);
    left_->SetEnabled(false);
    right_->SetEnabled(false);
    thread_ = std::thread(&Tracker::Watch, this);
}

void Tracker::Stop() {
    steer_ = 0;
    {
        std::lock_guard<std::mutex> l(m_);
        stopping_ = true;
        running_ = false;
        target_ = 0;
    }
    cv_.notify_all();
    if (thread_.joinable()) thread_.join();
    left_.reset();       // waits for a running OnFrame()
    right_.reset();
}

// ---------------------------------------------------------------------
// Requests (any thread)
// ---------------------------------------------------------------------

bool Tracker::Lock(const std::string& camera, double x, double y,
                   std::optional<std::chrono::steady_clock::time_point> /*taken*/, bool steer, SourceId person, std::string* error) {
    if (!config_.enabled) { *error = "tracking is switched off in the config"; return false; }
    if (camera != "left" && camera != "right") { *error = "no such camera"; return false; }
    if (!std::isfinite(x) || !std::isfinite(y)) { *error = "not a point in the picture"; return false; }
    const SystemState s = deps_.state->Get();
    const size_t i = camera == "left" ? 0 : 1;
    if (s.vision.cameras.size() <= i || s.vision.cameras[i].state != CameraState::Streaming) {
        *error = "the " + camera + " camera is not delivering images";
        return false;
    }
    const RoiStatus& roi = s.vision.cameras[i].roi;
    if (x < roi.offset_x || y < roi.offset_y || x >= roi.offset_x + roi.width || y >= roi.offset_y + roi.height) {
        *error = "this point is outside the picture";
        return false;
    }
    const char* no = s.motion.state != MotionState::Armed ? "only watching: the gimbal is not armed"
                     : !s.calibration.running.empty()     ? kCalibrating
                                                          : nullptr;

    std::lock_guard<std::mutex> l(m_);
    if (!running_) { *error = "the tracker is not running"; return false; }
    target_ = ++last_target_;
    person_ = person;
    steer_ = steer && !no ? target_ : 0;
    steering_message_ = steer && no ? no : "";
    point_ = {x, y};
    camera_ = camera;
    last_frame_ = Clock::now();
    status_ = {};
    status_.enabled = true;
    status_.state = TrackState::Acquire;
    status_.camera = camera;
    status_.x = x;
    status_.y = y;
    changed_ = true;
    left_->SetEnabled(i == 0);
    right_->SetEnabled(i == 1);
    cv_.notify_all();
    LOG_INFO("track") << "new target at " << std::lround(x) << ", " << std::lround(y) << " in the " << camera
                      << " camera" << (steer_ ? "" : ", only watching");
    return true;
}

void Tracker::Drop() {
    steer_ = 0;
    std::lock_guard<std::mutex> l(m_);
    if (target_) End("");
}

void Tracker::End(const std::string& why) {
    steer_ = 0;
    target_ = 0;
    status_.state = TrackState::Off;
    status_.message = why;
    status_.confidence = status_.fps = 0;
    steering_message_.clear();
    changed_ = true;
    if (left_) left_->SetEnabled(false);
    if (right_) right_->SetEnabled(false);
    cv_.notify_all();
    LOG_INFO("track") << "target dropped" << (why.empty() ? "" : ": ") << why;
}

void Tracker::EndSteering(uint64_t target, const char* why) {
    if (!steer_.compare_exchange_strong(target, 0)) return;
    steering_message_ = why;
    changed_ = true;
    cv_.notify_all();
    LOG_INFO("track") << "no longer steering: " << why;
}

// ---------------------------------------------------------------------
// Motion thread: no waiting, no allocation
// ---------------------------------------------------------------------

SourceInput Tracker::Read(Clock::time_point now) {
    SourceInput in;
    const uint64_t target = steer_.load();
    if (!target) return in;
    {
        // If a result is being written right now, the previous one will do.
        std::unique_lock<std::mutex> l(aim_m_, std::try_to_lock);
        if (l) read_ = aim_;
    }
    in.connected = true;
    in.person = person_;
    // Sources must be at rest once before they count.
    if (read_.target != target || rested_ != target) {
        rested_ = target;
        return in;
    }
    if (now - read_.made > dry_) {
        uint64_t expected = target;
        steer_.compare_exchange_strong(expected, 0);
        return {};
    }
    const Angles a = read_.point.After(Seconds(now - read_.point.time) + config_.latency_ms / 1000);
    if (!std::isfinite(a.yaw) || !std::isfinite(a.pitch)) return in;
    in.kind = SourceInput::Kind::Aim;
    in.yaw = a.yaw;
    in.pitch = a.pitch;
    in.yaw_vel = read_.point.velocity.yaw;
    in.pitch_vel = read_.point.velocity.pitch;
    return in;
}

void Tracker::Overridden() { steer_ = 0; }

// ---------------------------------------------------------------------
// Pictures
// ---------------------------------------------------------------------

void Tracker::OnFrame(const std::string& camera, const camera::Frame& frame) {
    std::lock_guard<std::mutex> work(work_m_);
    uint64_t target;
    {
        std::lock_guard<std::mutex> l(m_);
        if (!target_ || camera != camera_) return;
        target = target_;
        if (following_ != target) {
            following_ = target;
            follower_.Start(point_);
            last_pose_ = last_result_ = {};
            pose_lost_ = false;
            fps_ = latency_ms_ = 0;
        }
        last_frame_ = Clock::now();
    }
    track::Picture p;
    if (!track::ToGray(frame, &p.image)) {
        std::lock_guard<std::mutex> l(m_);
        if (target_ == target) End("tracking can't read the pixel format " + frame.pixel_format);
        return;
    }
    p.offset_x = frame.offset_x;
    p.offset_y = frame.offset_y;
    p.time = frame.exposure_time.time_since_epoch().count() ? frame.exposure_time : frame.host_time;
    if (deps_.poses) p.gimbal = deps_.poses->Get(p.time);
    if (p.gimbal) {
        last_pose_ = p.time;
        pose_lost_ = false;
    } else if (last_pose_ != Clock::time_point{} && !pose_lost_) {
        // Taking the gimbal as still while it moves would be worse than waiting.
        if (p.time - last_pose_ < kNoPose) return;
        pose_lost_ = true;
    }
    const CameraModel model = deps_.model(camera);
    follower_.Process(p, model);

    // May it steer?
    const char* no = nullptr;
    const auto aim = follower_.aim();
    if (!p.gimbal) {
        no = "only watching: the position of the gimbal is not known";
    } else if (model.crosshair.x < p.offset_x + kCrosshairMargin || model.crosshair.y < p.offset_y + kCrosshairMargin ||
               model.crosshair.x > p.offset_x + p.image.width - kCrosshairMargin ||
               model.crosshair.y > p.offset_y + p.image.height - kCrosshairMargin) {
        // It would steer the target out of sight.
        no = "only watching: the crosshair is outside the picture, move the ROI";
    } else if (std::abs(p.gimbal->pitch) > kSteep || (aim && std::abs(aim->at.pitch) > kSteep)) {
        no = "only watching: too steep to follow";
    }

    const auto now = Clock::now();
    if (aim && !no) {
        std::lock_guard<std::mutex> l(aim_m_);
        aim_ = {target, now, *aim};
    }
    const double age_ms = 1000 * Seconds(now - p.time);
    if (last_result_ != Clock::time_point{}) {
        const double dt = Seconds(now - last_result_), k = std::min(1.0, 2 * dt);
        fps_ += k * (1 / std::max(dt, 1e-4) - fps_);
        latency_ms_ += k * (age_ms - latency_ms_);
    } else {
        latency_ms_ = age_ms;
    }
    last_result_ = now;

    if (deps_.observer && follower_.confident() && p.gimbal) {
        deps_.observer({camera, *p.gimbal, follower_.pixel(), follower_.confidence()});
    }

    std::lock_guard<std::mutex> l(m_);
    if (target_ != target) return;   // dropped or replaced meanwhile
    if (follower_.state() == TrackState::Off) return End(follower_.message());
    if (no) EndSteering(target, no);
    if (status_.state != follower_.state()) { changed_ = true; cv_.notify_all(); }
    status_.state = follower_.state();
    status_.x = follower_.pixel().x;
    status_.y = follower_.pixel().y;
    status_.width = follower_.width();
    status_.height = follower_.height();
    status_.confidence = follower_.confidence();
    status_.yaw = std::remainder(follower_.direction().yaw, 1.0);
    status_.pitch = follower_.direction().pitch;
    status_.fps = fps_;
    status_.latency_ms = latency_ms_;
}

// ---------------------------------------------------------------------
// Status, and what no picture will notice
// ---------------------------------------------------------------------

void Tracker::Watch() {
    uint64_t steered = 0;
    std::unique_lock<std::mutex> l(m_);
    while (!stopping_) {
        const auto woken = [&] { return stopping_ || changed_; };
        if (target_) cv_.wait_for(l, kPublishEvery, woken);
        else cv_.wait(l, woken);
        if (stopping_) break;
        changed_ = false;

        const SystemState s = deps_.state->Get();
        const auto now = Clock::now();
        if (target_ && now - last_frame_ > kNoFrames) End("the camera stopped delivering images");
        if (target_ && s.motion.state != MotionState::Armed) {
            EndSteering(target_, "only watching: the gimbal is not armed");
        }
        if (target_ && !s.calibration.running.empty()) EndSteering(target_, kCalibrating);
        if (target_ && steer_ == target_ && now - last_frame_ > dry_) {
            EndSteering(target_, "no longer steering: no images");
        }
        status_.steering = target_ && steer_ == target_;
        // Read() or Overridden() ended it, neither of which can leave a message.
        if (target_ && steered == target_ && !status_.steering && steering_message_.empty()) taken_ = target_;
        if (target_ && taken_ == target_) {
            steering_message_ = s.motion.state == MotionState::Armed ? "no longer steering: the gimbal was moved by hand"
                                                                     : "only watching: the gimbal is not armed";
        }
        steered = status_.steering ? target_ : 0;
        if (target_) {
            status_.message = steering_message_;
            if (status_.steering) {
                Aim aim;
                {
                    std::lock_guard<std::mutex> a(aim_m_);
                    aim = aim_;
                }
                const auto beyond = [](double v, const AxisStatus& axis) {
                    return v < axis.min_rev + kUnreached || v > axis.max_rev - kUnreached;
                };
                if (aim.target == target_ && (beyond(aim.point.at.yaw, s.motion.yaw) || beyond(aim.point.at.pitch, s.motion.pitch))) {
                    status_.message = "the target is beyond the travel limits";
                }
            }
        }
        deps_.state->SetTrack(status_);
    }
}

}  // namespace turret
