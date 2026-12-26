#include "turret/input/web_source.h"

#include <algorithm>
#include <cmath>

namespace turret {

void WebSource::ExpireLocked(Clock::time_point now) const {
    if (holder_ != 0 && now - last_seen_ > client_timeout_) holder_ = 0;
}

void WebSource::ClearLocked() {
    yaw_ = pitch_ = aim_yaw_ = aim_pitch_ = trigger_ = 0;
    last_jog_ = {};
}

bool WebSource::Acquire(uint64_t client, bool force) {
    if (client == 0) return false;
    std::lock_guard<std::mutex> l(m_);
    const auto now = Clock::now();
    ExpireLocked(now);
    if (holder_ != 0 && holder_ != client && !force) return false;
    if (holder_ != client) ClearLocked();
    holder_ = client;
    last_seen_ = now;
    return true;
}

bool WebSource::Jog(uint64_t client, double yaw, double pitch, bool fine) {
    if (!std::isfinite(yaw) || !std::isfinite(pitch)) return false;
    std::lock_guard<std::mutex> l(m_);
    const auto now = Clock::now();
    ExpireLocked(now);
    if (client == 0 || holder_ != client) return false;
    yaw_ = std::clamp(yaw, -1.0, 1.0);
    pitch_ = std::clamp(pitch, -1.0, 1.0);
    fine_ = fine;
    last_seen_ = last_jog_ = now;
    return true;
}

bool WebSource::Aim(uint64_t client, double dyaw, double dpitch) {
    if (!std::isfinite(dyaw) || !std::isfinite(dpitch)) return false;
    std::lock_guard<std::mutex> l(m_);
    const auto now = Clock::now();
    ExpireLocked(now);
    if (client == 0 || holder_ != client) return false;
    // More than half a turn at once is nonsense.
    aim_yaw_ = std::clamp(aim_yaw_ + dyaw, -0.5, 0.5);
    aim_pitch_ = std::clamp(aim_pitch_ + dpitch, -0.5, 0.5);
    last_seen_ = last_aim_ = now;
    return true;
}

bool WebSource::Trigger(uint64_t client, double value) {
    if (!std::isfinite(value)) return false;
    std::lock_guard<std::mutex> l(m_);
    const auto now = Clock::now();
    ExpireLocked(now);
    if (client == 0 || holder_ != client) return false;
    trigger_ = std::clamp(value, 0.0, 1.0);
    last_seen_ = last_trigger_ = now;
    return true;
}

void WebSource::KeepAlive(uint64_t client) {
    std::lock_guard<std::mutex> l(m_);
    if (client != 0 && holder_ == client) last_seen_ = Clock::now();
}

void WebSource::Release(uint64_t client) {
    std::lock_guard<std::mutex> l(m_);
    if (client != 0 && holder_ == client) { holder_ = 0; ClearLocked(); }
}

uint64_t WebSource::holder() const {
    std::lock_guard<std::mutex> l(m_);
    ExpireLocked(Clock::now());
    return holder_;
}

SourceInput WebSource::Read(Clock::time_point now) {
    std::lock_guard<std::mutex> l(m_);
    ExpireLocked(now);
    SourceInput in;
    in.connected = holder_ != 0;
    if (in.connected && now - last_jog_ <= jog_timeout_) {
        const double scale = fine_ ? teleop_.fine_scale : 1.0;
        in.yaw_vel = StickToVelocity(yaw_, teleop_.yaw, scale);
        in.pitch_vel = StickToVelocity(pitch_, teleop_.pitch, scale);
    }
    if (in.connected && now - last_trigger_ <= jog_timeout_) in.trigger = trigger_;
    // Keys win over the mouse while both are used.
    if (in.connected && !in.moving() && (aim_yaw_ != 0 || aim_pitch_ != 0) && now - last_aim_ <= jog_timeout_) {
        in.kind = SourceInput::Kind::Nudge;
        in.yaw = aim_yaw_;
        in.pitch = aim_pitch_;
    }
    aim_yaw_ = aim_pitch_ = 0;
    return in;
}

}  // namespace turret
