#pragma once
// Where the gimbal pointed at any moment of the last half second or so. The
// motion thread adds a reading every cycle; whoever processes camera images
// asks for the pose at the time of the exposure. Thread-safe.

#include <array>
#include <chrono>
#include <cstddef>
#include <mutex>
#include <optional>

namespace turret {

struct Pose {
    double yaw = 0, pitch = 0;           // rev, gimbal frame, measured
    double yaw_vel = 0, pitch_vel = 0;   // rev/s, measured
};

class PoseHistory {
public:
    using Clock = std::chrono::steady_clock;
    // Beyond the newest reading a pose is carried on for this long, at most.
    static constexpr std::chrono::milliseconds kMaxExtrapolation{30};

    void Add(Clock::time_point t, const Pose& p) {
        std::lock_guard<std::mutex> l(m_);
        if (count_ > 0 && t <= At(count_ - 1).t) return;
        ring_[(first_ + count_) % ring_.size()] = {t, p};
        if (count_ < ring_.size()) ++count_;
        else first_ = (first_ + 1) % ring_.size();
    }
    // The motors were lent or lost: older readings say nothing any more.
    void Clear() { std::lock_guard<std::mutex> l(m_); count_ = 0; }

    // Interpolated. Nothing if t is older than the history or too new.
    std::optional<Pose> Get(Clock::time_point t) const {
        std::lock_guard<std::mutex> l(m_);
        if (count_ == 0 || t < At(0).t) return std::nullopt;
        const Entry& last = At(count_ - 1);
        if (t >= last.t) {
            if (t - last.t > kMaxExtrapolation) return std::nullopt;
            const double dt = Seconds(t - last.t);
            Pose p = last.p;
            p.yaw += p.yaw_vel * dt;
            p.pitch += p.pitch_vel * dt;
            return p;
        }
        size_t lo = 0, hi = count_ - 1;  // At(lo).t <= t < At(hi).t
        while (hi - lo > 1) {
            const size_t mid = (lo + hi) / 2;
            (At(mid).t <= t ? lo : hi) = mid;
        }
        const Entry &a = At(lo), &b = At(hi);
        const double f = Seconds(t - a.t) / Seconds(b.t - a.t);
        const auto mix = [f](double x, double y) { return x + f * (y - x); };
        return Pose{mix(a.p.yaw, b.p.yaw), mix(a.p.pitch, b.p.pitch),
                    mix(a.p.yaw_vel, b.p.yaw_vel), mix(a.p.pitch_vel, b.p.pitch_vel)};
    }

private:
    struct Entry { Clock::time_point t; Pose p; };
    static double Seconds(Clock::duration d) { return std::chrono::duration<double>(d).count(); }
    const Entry& At(size_t i) const { return ring_[(first_ + i) % ring_.size()]; }

    mutable std::mutex m_;
    std::array<Entry, 256> ring_{};
    size_t first_ = 0, count_ = 0;
};

}  // namespace turret
