#pragma once
// Joystick -> velocity shaping for manual control.
//
// The gimbal itself only understands velocities (rev/s) and targets; this
// file is the "feel" layer between a raw stick value and that velocity:
//
//   stick (-1..1)
//     -> deadzone, rescaled so output starts at 0 at the deadzone edge
//     -> expo curve        (fine control near centre, full speed at the end)
//     -> * gain            (rev/s at full deflection)
//     -> * scale           (e.g. 0.2 while the "fine" button is held)
//     -> clamp to max      (teleop speed cap)
//
// Nothing here talks to hardware, so it is safe to tweak and easy to test.

#include <algorithm>
#include <cmath>

#include "constants.h"

namespace turret {

struct StickProfile {
    double gain_rev_s = 0.25;  // velocity at full deflection
    double max_rev_s = 0.25;   // never command more than this
    double deadzone = 0.08;    // 0..1
    double expo = 0.5;         // 0 = linear, 1 = cubic
};

// Shape one stick axis into a velocity in rev/s.
inline double StickToVelocity(double stick, const StickProfile& p, double scale = 1.0) {
    const double mag = std::abs(stick);
    if (mag <= p.deadzone) return 0.0;

    // Rescale [deadzone, 1] -> [0, 1] so there is no step at the edge.
    double x = std::min(1.0, (mag - p.deadzone) / (1.0 - p.deadzone));
    // Classic RC expo: blend of linear and cubic.
    x = (1.0 - p.expo) * x + p.expo * x * x * x;

    const double v = std::copysign(x * p.gain_rev_s * scale, stick);
    return std::clamp(v, -p.max_rev_s, p.max_rev_s);
}

inline StickProfile YawStickProfile() {
    namespace T = Constants::Teleop;
    return {T::YAW_GAIN_REV_S, T::YAW_MAX_REV_S, T::DEADZONE, T::EXPO};
}

inline StickProfile PitchStickProfile() {
    namespace T = Constants::Teleop;
    return {T::PITCH_GAIN_REV_S, T::PITCH_MAX_REV_S, T::DEADZONE, T::EXPO};
}

}  // namespace turret
