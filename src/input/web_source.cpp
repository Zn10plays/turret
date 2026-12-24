#include "turret/input/web_source.h"

#include <algorithm>
#include <cmath>

namespace turret {

void WebSource::ExpireLocked(Clock::time_point now) const {
    if (holder_ != 0 && now - last_seen_ > client_timeout_) holder_ = 0;
}

bool WebSource::Acquire(uint64_t client, bool force) {
    if (client == 0) return false;
    std::lock_guard<std::mutex> l(m_);
    const auto now = Clock::now();
    ExpireLocked(now);
    if (holder_ != 0 && holder_ != client && !force) return false;
    if (holder_ != client) { yaw_ = pitch_ = 0; last_jog_ = {}; }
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

void WebSource::KeepAlive(uint64_t client) {
    std::lock_guard<std::mutex> l(m_);
    if (client != 0 && holder_ == client) last_seen_ = Clock::now();
}

void WebSource::Release(uint64_t client) {
    std::lock_guard<std::mutex> l(m_);
    if (client != 0 && holder_ == client) { holder_ = 0; yaw_ = pitch_ = 0; }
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
    return in;
}

}  // namespace turret
