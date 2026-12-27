#include "turret/track/direction_filter.h"

#include <algorithm>
#include <cmath>

namespace turret::track {
namespace {
constexpr double kTau = 6.283185307179586;
constexpr double kStartSpeed = 0.15;   // rev/s, standard deviation
}  // namespace

double DirectionFilter::Narrow() const { return std::max(std::cos(pitch_.x * kTau), 0.05); }

void DirectionFilter::Reset(Angles at, double sigma) {
    pitch_ = {at.pitch, 0, sigma * sigma, 0, kStartSpeed * kStartSpeed};
    const double n = Narrow();
    yaw_ = {at.yaw, 0, sigma * sigma / (n * n), 0, kStartSpeed * kStartSpeed / (n * n)};
}

void DirectionFilter::Axis::Predict(double dt, double keep, double q) {
    x += v * dt;
    v *= keep;
    pxx += dt * (2 * pxv + dt * pvv) + q * dt * dt * dt / 3;
    pxv += dt * pvv + q * dt * dt / 2;
    pvv += q * dt;
}

void DirectionFilter::Axis::Update(double error, double r) {
    const double s = pxx + r, kx = pxx / s, kv = pxv / s;
    x += kx * error;
    v += kv * error;
    pvv -= kv * pxv;
    pxv -= kx * pxv;
    pxx -= kx * pxx;
}

void DirectionFilter::Predict(double dt, double damping) {
    if (dt <= 0) return;
    const double keep = std::exp(-damping * dt), n = Narrow();
    yaw_.Predict(dt, keep, kAcceleration / (n * n));
    pitch_.Predict(dt, keep, kAcceleration);
}

bool DirectionFilter::Update(Angles measured, double sigma) {
    const double n = Narrow(), r = sigma * sigma;
    const double ey = std::remainder(measured.yaw - yaw_.x, 1.0), ep = measured.pitch - pitch_.x;
    if (ey * ey / (yaw_.pxx + r / (n * n)) + ep * ep / (pitch_.pxx + r) > kGate * kGate) return false;
    yaw_.Update(ey, r / (n * n));
    pitch_.Update(ep, r);
    return true;
}

void DirectionFilter::Move(Angles at, Angles velocity) {
    yaw_.x = at.yaw;
    yaw_.v = velocity.yaw;
    pitch_.x = at.pitch;
    pitch_.v = velocity.pitch;
}

double DirectionFilter::speed() const { return std::hypot(yaw_.v * Narrow(), pitch_.v); }
double DirectionFilter::speed_sigma() const { return std::hypot(std::sqrt(yaw_.pvv) * Narrow(), std::sqrt(pitch_.pvv)); }
double DirectionFilter::sigma() const { return std::hypot(std::sqrt(yaw_.pxx) * Narrow(), std::sqrt(pitch_.pxx)); }

}  // namespace turret::track
