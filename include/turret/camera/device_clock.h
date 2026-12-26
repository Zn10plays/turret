#pragma once
// Translates a camera's own time stamps to steady_clock.
//
// An image arrives after its exposure, its read-out and a delay that varies
// with the load of the computer but is never below some minimum. So the
// smallest difference seen between arrival and time stamp is the best one. As
// the two clocks run at slightly different speeds, it may slowly grow again.

#include <algorithm>
#include <chrono>
#include <cmath>

namespace turret::camera {

class DeviceClock {
public:
    using Clock = std::chrono::steady_clock;
    // Faster than crystals drift apart; costs 0.2 ms of accuracy per second
    // in which no image arrives without delay.
    static constexpr double kMaxDrift = 200e-6;
    // Beyond this it is not a delay: the camera's clock was reset.
    static constexpr std::chrono::seconds kReset{2};

    // `stamp`: the camera's clock. `known_delay`: what must have passed between
    // the stamp and the arrival (exposure and read-out). Images in order.
    Clock::time_point ToHost(std::chrono::nanoseconds stamp, Clock::time_point arrival, Clock::duration known_delay) {
        const auto offset = arrival.time_since_epoch() - known_delay - stamp;
        const auto step = stamp - last_;
        if (!started_ || step.count() < 0 || offset - offset_ > kReset || offset_ - offset > kReset) {
            offset_ = offset;
            started_ = true;
        } else {
            offset_ = std::min(offset, offset_ + std::chrono::nanoseconds(std::llround(step.count() * kMaxDrift)));
        }
        last_ = stamp;
        return Clock::time_point(std::chrono::duration_cast<Clock::duration>(stamp + offset_));
    }

private:
    bool started_ = false;
    std::chrono::nanoseconds offset_{0}, last_{0};   // host - camera
};

}  // namespace turret::camera
