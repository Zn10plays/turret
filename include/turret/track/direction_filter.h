#pragma once
// Kalman filter for the direction of a target in the world frame of
// CameraModel: position and constant velocity, disturbed by random
// acceleration. In rev and seconds. Yaw is continuous: it doesn't jump at half
// a turn.

#include "turret/calib/camera_model.h"

namespace turret::track {

class DirectionFilter {
public:
    // What targets do: about 0.1 rev/s^2 (40 degrees/s^2) for a quarter of a second.
    static constexpr double kAcceleration = 0.005;   // rev^2/s^3
    static constexpr double kGate = 5;               // standard deviations

    // Start here, at an unknown speed. sigma: of this measurement, rev.
    void Reset(Angles at, double sigma);
    // Let time pass. damping: 1/s, the speed is no longer trusted and fades.
    void Predict(double dt, double damping = 0);
    // False, and nothing changed: too far off to be the target.
    bool Update(Angles measured, double sigma);
    // The same target and speed, described in another way.
    void Move(Angles at, Angles velocity);

    Angles at() const { return {yaw_.x, pitch_.x}; }
    Angles velocity() const { return {yaw_.v, pitch_.v}; }   // rev/s
    double speed() const;             // rev/s along the sky
    double speed_sigma() const;
    double sigma() const;             // of the direction, rev along the sky

private:
    struct Axis {
        double x = 0, v = 0;
        double pxx = 0, pxv = 0, pvv = 0;
        void Predict(double dt, double keep, double q);
        void Update(double error, double r);
    };
    double Narrow() const;            // a step in yaw is this much shorter up there

    Axis yaw_, pitch_;
};

}  // namespace turret::track
