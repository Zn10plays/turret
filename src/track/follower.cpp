#include "turret/track/follower.h"

#include <algorithm>
#include <cmath>

namespace turret::track {
namespace {

constexpr double kTau = 6.283185307179586;
constexpr int kConfirm = 4;             // pictures until a new target counts
constexpr int kConfirmAgain = 2;        // after it was lost
constexpr auto kAcquireTime = std::chrono::milliseconds(700);
constexpr auto kTooFastTime = std::chrono::milliseconds(100);
constexpr double kPoseTiming = 0.0007;  // s, how well exposure and gimbal position go together
constexpr double kFading = 2.0;         // 1/s, how fast a lost target is thought to stop
constexpr double kSlowPictures = 0.02;  // s between pictures: time to search more places in each
constexpr double kBefore = 0.1;         // s, see Follower::Before()
constexpr double kVelocityStep = 0.01;  // s

double Seconds(std::chrono::steady_clock::duration d) { return std::chrono::duration<double>(d).count(); }
std::chrono::steady_clock::duration Millis(double ms) {
    return std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double, std::milli>(ms));
}
bool Same(const CameraModel& a, const CameraModel& b) {
    return a.fx == b.fx && a.fy == b.fy && a.cx == b.cx && a.cy == b.cy && a.distortion == b.distortion &&
           a.mount_yaw == b.mount_yaw && a.mount_pitch == b.mount_pitch && a.mount_roll == b.mount_roll;
}
Angles Near(Angles a, double yaw) { return {yaw + std::remainder(a.yaw - yaw, 1.0), a.pitch}; }

}  // namespace

void Follower::Start(Pixel point) {
    start_ = pixel_ = point;
    started_ = pose_known_ = confident_ = false;
    good_ = 0;
    remembered_ = 0;
    width_ = height_ = confidence_ = 0;
    aim_.reset();
    message_.clear();
    state_ = TrackState::Acquire;
}

void Follower::End(const std::string& why) {
    state_ = TrackState::Off;
    message_ = why;
    aim_.reset();
    confident_ = false;
    confidence_ = 0;
}

// The camera model or our idea of the gimbal's position has changed: the
// target is still at the same place in the picture.
void Follower::Rebase(const CameraModel& model, const Pose& pose) {
    const Angles old{pose_.yaw, pose_.pitch}, now{pose.yaw, pose.pitch};
    const Angles at = filter_.at(), v = filter_.velocity();
    const auto p = model_.Project(at, old);
    const auto q = model_.Project({at.yaw + v.yaw * kVelocityStep, at.pitch + v.pitch * kVelocityStep}, old);
    if (!p || !q) return;
    const Angles a = Near(model.WorldDirection(*p, now), now.yaw);
    const Angles b = Near(model.WorldDirection(*q, now), a.yaw);
    remembered_ = 0;
    filter_.Move(a, {(b.yaw - a.yaw) / kVelocityStep, (b.pitch - a.pitch) / kVelocityStep});
}

void Follower::Remember(Clock::time_point t) {
    past_[remembered_++ % past_.size()] = {t, filter_};
}

// Going behind something, the target seems to slow down and stop: what is still
// visible of it does. So what counts is how it moved a moment earlier.
void Follower::Before(Clock::time_point t) {
    const size_t n = std::min(remembered_, past_.size());
    for (size_t i = 1; i <= n; ++i) {
        const Past& past = past_[(remembered_ - i) % past_.size()];
        const double age = Seconds(t - past.time);
        if (age < kBefore) continue;
        if (age > 3 * kBefore) return;
        filter_ = past.filter;
        filter_.Predict(age);
        return;
    }
}

void Follower::Process(const Picture& p, const CameraModel& model) {
    if (state_ == TrackState::Off) return;
    confident_ = false;
    const Pose pose = p.gimbal.value_or(pose_);
    if (!started_) {
        if (!image_.Start(p.image, start_.x - p.offset_x, start_.y - p.offset_y)) {
            return End("there is nothing to follow at this point");
        }
        started_ = true;
        last_ = since_ = seen_ = slow_ = p.time;
        model_ = model;
        pose_ = pose;
        pose_known_ = p.gimbal.has_value();
        const Angles g{pose.yaw, pose.pitch};
        filter_.Reset(Near(model.WorldDirection(start_, g), g.yaw), 0.02);
        Measure(p, model, pose, start_, 0);
        return;
    }
    const double dt = Seconds(p.time - last_);
    if (dt <= 0) return;
    // Yesterday's gimbal position with today's camera model, or the other way
    // round, would look like a jump of the target.
    if (p.gimbal.has_value() != pose_known_) Rebase(model, pose);
    else if (!Same(model, model_)) Rebase(model, pose_);
    model_ = model;
    pose_known_ = p.gimbal.has_value();
    last_ = p.time;

    filter_.Predict(dt, state_ == TrackState::Reacquire ? kFading : 0);
    const auto expected = model.Project(filter_.at(), {pose.yaw, pose.pitch});
    const bool found = expected && Measure(p, model, pose, *expected, dt);
    if (state_ == TrackState::Track) {
        if (found) Remember(p.time);
        else Before(p.time);
    }
    if (!found) {
        good_ = 0;
        confidence_ = 0;
        if (expected) pixel_ = *expected;
    }
    pose_ = pose;

    const auto enter = [&](TrackState s) { state_ = s; since_ = p.time; };
    switch (state_) {
        case TrackState::Acquire:
            if (good_ >= kConfirm) enter(TrackState::Track);
            else if (p.time - since_ > kAcquireTime) return End("there is nothing to follow at this point");
            break;
        case TrackState::Track:
            if (!found) enter(TrackState::Coast);
            break;
        case TrackState::Coast:
            if (found) enter(TrackState::Track);
            else if (p.time - seen_ > Millis(config_.coast_ms)) enter(TrackState::Reacquire);
            break;
        case TrackState::Reacquire:
            if (good_ >= kConfirmAgain) enter(TrackState::Track);
            else if (!found && p.time - since_ > Millis(config_.reacquire_ms)) return End("the target was lost");
            break;
        case TrackState::Off:
            return;
    }
    if (filter_.speed() < config_.max_speed || filter_.speed_sigma() > 0.3 * config_.max_speed) slow_ = p.time;
    else if (p.time - slow_ > kTooFastTime) return End("the target is too fast");
    UpdateAim(p, model, pose);
}

bool Follower::Measure(const Picture& p, const CameraModel& model, const Pose& pose, Pixel expected, double dt) {
    const bool wide = state_ == TrackState::Acquire || state_ == TrackState::Reacquire;
    // As far as it may have come in the meantime.
    double radius = 0;
    if (wide) radius = kTau * model.fx * std::min(3 * filter_.sigma(), 0.5) + 2 * image_.size();
    const ImageTracker::Found f = image_.Find(p.image, expected.x - p.offset_x, expected.y - p.offset_y, radius,
                                               dt > kSlowPictures ? 4 : 2);
    if (!f.ok) return false;

    const Pixel at{f.x + p.offset_x, f.y + p.offset_y};
    const Angles g{pose.yaw, pose.pitch};
    const Angles dir = Near(model.WorldDirection(at, g), filter_.at().yaw);
    const double sigma = std::hypot(f.sigma / (kTau * model.fx),
                                    kPoseTiming * std::hypot(pose.yaw_vel, pose.pitch_vel));
    if (!filter_.Update(dir, sigma)) {
        // Searching widely, it may well turn up elsewhere: start from there,
        // and see whether it is confirmed.
        if (!wide) return false;
        filter_.Reset(dir, sigma);
        good_ = 0;
    }
    image_.Accept(p.image, f, dt);
    ++good_;
    seen_ = p.time;
    pixel_ = at;
    width_ = f.width;
    height_ = f.height;
    confidence_ = f.confidence;
    confident_ = f.confidence >= 0.5 && !f.partly && good_ >= kConfirmAgain;
    return true;
}

void Follower::UpdateAim(const Picture& p, const CameraModel& model, const Pose& pose) {
    if (state_ == TrackState::Reacquire) {
        if (aim_ && (aim_->velocity.yaw != 0 || aim_->velocity.pitch != 0)) {
            aim_->at = aim_->After(Seconds(p.time - aim_->time));
            aim_->velocity = {};
        }
        if (aim_) aim_->time = p.time;
        return;
    }
    if (state_ != TrackState::Track && state_ != TrackState::Coast) return;
    const Angles at = filter_.at(), v = filter_.velocity();
    const Angles a = Near(model.AimAt(at), pose.yaw);
    const Angles b = Near(model.AimAt({at.yaw + v.yaw * kVelocityStep, at.pitch + v.pitch * kVelocityStep}), a.yaw);
    aim_ = AimPoint{p.time, a, {(b.yaw - a.yaw) / kVelocityStep, (b.pitch - a.pitch) / kVelocityStep}};
}

}  // namespace turret::track
