#include "turret/calib/motion_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace turret {
namespace {

constexpr double kTau = 6.283185307179586;
constexpr size_t kMinSamples = 20;
constexpr double kMountPriorDeg = 3;         // how far off a bracket usually is
constexpr double kCentrePriorPx = 20;
constexpr double kCornerDistortion = 0.1;    // usual shift at the corners, share of the radius
constexpr double kSpeedScale = 0.05;         // rev/s; faster samples count less (timing)
constexpr double kMaxFocalSd = 0.01, kMaxRollSd = 0.3;
constexpr double kMinInliers = 0.8;
constexpr double kMaxErrorRev = 0.0005;      // of the gimbal's position, on top of 1 px
constexpr double kMaxFocalChange = 0.03;     // against the checkerboard's

enum Param { kFocal, kRoll, kTargetYaw, kTargetPitch, kMountPitch, kMountYaw, kCx, kCy, kK1, kParams };

struct State {
    CameraModel m;
    Angles target;

    void Add(Param p, double d) {
        switch (p) {
            case kFocal: m.fx *= std::exp(d); m.fy *= std::exp(d); break;   // d is relative
            case kRoll: m.mount_roll += d; break;
            case kTargetYaw: target.yaw += d; break;
            case kTargetPitch: target.pitch += d; break;
            case kMountPitch: m.mount_pitch += d; break;
            case kMountYaw: m.mount_yaw += d; break;
            case kCx: m.cx += d; break;
            case kCy: m.cy += d; break;
            case kK1: m.distortion[0] += d; break;
            case kParams: break;
        }
    }
};

struct Prior { double value = 0, sd = 0; };   // sd 0 = none

// Symmetric positive definite, n small. False if singular.
using Matrix = std::vector<std::vector<double>>;
bool Invert(Matrix a, Matrix* inverse) {
    const size_t n = a.size();
    // Parameters have very different units: scale them to a unit diagonal.
    std::vector<double> scale(n);
    for (size_t i = 0; i < n; ++i) {
        if (!(a[i][i] > 0)) return false;
        scale[i] = 1 / std::sqrt(a[i][i]);
    }
    Matrix r(n, std::vector<double>(n, 0));
    for (size_t i = 0; i < n; ++i) {
        r[i][i] = 1;
        for (size_t j = 0; j < n; ++j) a[i][j] *= scale[i] * scale[j];
    }
    for (size_t c = 0; c < n; ++c) {
        size_t pivot = c;
        for (size_t i = c + 1; i < n; ++i) if (std::abs(a[i][c]) > std::abs(a[pivot][c])) pivot = i;
        if (!(std::abs(a[pivot][c]) > 1e-12)) return false;
        std::swap(a[c], a[pivot]);
        std::swap(r[c], r[pivot]);
        const double d = 1 / a[c][c];
        for (size_t j = 0; j < n; ++j) { a[c][j] *= d; r[c][j] *= d; }
        for (size_t i = 0; i < n; ++i) {
            const double f = a[i][c];
            if (i == c || f == 0) continue;
            for (size_t j = 0; j < n; ++j) { a[i][j] -= f * a[c][j]; r[i][j] -= f * r[c][j]; }
        }
    }
    for (size_t i = 0; i < n; ++i) for (size_t j = 0; j < n; ++j) r[i][j] *= scale[i] * scale[j];
    *inverse = std::move(r);
    return true;
}

double Median(std::vector<double> v) {
    if (v.empty()) return 0;
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
}

class Solver {
public:
    Solver(const std::vector<MotionSample>& samples, const CameraModel& start) : samples_(samples) {
        s_.m = start;
        const double r2 = (std::pow(start.width, 2) + std::pow(start.height, 2)) / 4;
        priors_[kMountPitch] = {0, kMountPriorDeg};
        priors_[kMountYaw] = {0, kMountPriorDeg};
        priors_[kCx] = {(start.width - 1) / 2.0, kCentrePriorPx};
        priors_[kCy] = {(start.height - 1) / 2.0, kCentrePriorPx};
        half_diagonal2_ = r2;
        weight_.assign(samples.size(), 1);
    }

    // Focal length, roll and target from a flat picture of the world, where
    // the problem is linear. Works from any starting point, with outliers.
    bool Start(bool keep_lens) {
        const CameraModel& m = s_.m;
        std::vector<double> w(samples_.size(), 1);
        double a = 0, b = 0;
        for (int round = 0; round < 30; ++round) {
            // x = -a u + b v + tx, y = b u + a v + ty; a = f cos(roll), b = f sin(roll)
            double sw = 0, mu = 0, mv = 0, mx = 0, my = 0;
            for (size_t i = 0; i < samples_.size(); ++i) {
                const Row r = Flat(i);
                sw += w[i]; mu += w[i] * r.u; mv += w[i] * r.v; mx += w[i] * r.x; my += w[i] * r.y;
            }
            mu /= sw; mv /= sw; mx /= sw; my /= sw;
            double spread = 0, sa = 0, sb = 0;
            for (size_t i = 0; i < samples_.size(); ++i) {
                const Row r = Flat(i);
                const double u = r.u - mu, v = r.v - mv, x = r.x - mx, y = r.y - my;
                spread += w[i] * (u * u + v * v);
                sa += w[i] * (y * v - x * u);
                sb += w[i] * (x * v + y * u);
            }
            if (!(spread > 1e-9)) return false;
            a = sa / spread;
            b = sb / spread;
            const double tx = mx + a * mu - b * mv, ty = my - b * mu - a * mv;
            for (size_t i = 0; i < samples_.size(); ++i) {
                const Row r = Flat(i);
                w[i] = 1 / std::max(1.0, std::hypot(r.x + a * r.u - b * r.v - tx, r.y - b * r.u - a * r.v - ty));
            }
        }
        const double f = std::hypot(a, b);
        if (!(f > 50 && f < 1e6)) return false;
        if (!keep_lens) { s_.m.fx = s_.m.fy = f; }
        s_.m.mount_roll = std::atan2(b, a) * 360 / kTau;
        s_.m.mount_yaw = s_.m.mount_pitch = 0;
        std::vector<double> yaw, pitch;
        const double first = m.WorldDirection(samples_[0].pixel, At(0)).yaw;
        for (size_t i = 0; i < samples_.size(); ++i) {
            const Angles d = m.WorldDirection(samples_[i].pixel, At(i));
            yaw.push_back(first + std::remainder(d.yaw - first, 1.0));
            pitch.push_back(d.pitch);
        }
        s_.target = {Median(yaw), Median(pitch)};
        return true;
    }

    // Robust least squares over `params`. False if they cannot be told apart.
    bool Solve(const std::vector<Param>& params) {
        // Distortion counts by what it does to the picture.
        priors_[kK1] = {0, kCornerDistortion * s_.m.fx * s_.m.fx / half_diagonal2_};
        const size_t n = params.size();
        double damping = 1e-3;
        Reweigh();
        double cost = Cost(s_, params);
        for (int round = 0; round < 60; ++round) {
            Matrix h(n, std::vector<double>(n, 0));
            std::vector<double> g(n, 0);
            Normal(params, &h, &g);
            Matrix damped = h, inv;
            for (size_t i = 0; i < n; ++i) damped[i][i] *= 1 + damping;
            if (!Invert(damped, &inv)) return false;
            State next = s_;
            for (size_t i = 0; i < n; ++i) {
                double d = 0;
                for (size_t j = 0; j < n; ++j) d -= inv[i][j] * g[j];
                next.Add(params[i], d);
            }
            const double next_cost = Cost(next, params);
            if (!(next_cost < cost)) {
                if ((damping *= 10) > 1e9) break;
                continue;
            }
            const bool done = cost - next_cost < 1e-9 * cost;
            s_ = next;
            damping = std::max(damping / 10, 1e-9);
            Reweigh();
            cost = Cost(s_, params);
            if (done) break;
        }
        Matrix h(n, std::vector<double>(n, 0));
        std::vector<double> g(n, 0);
        Normal(params, &h, &g);
        return Invert(h, &covariance_);
    }

    const State& state() const { return s_; }
    double Sd(size_t i) const { return std::sqrt(covariance_[i][i]); }
    int used() const { return static_cast<int>(std::count_if(weight_.begin(), weight_.end(), [](double w) { return w > 0; })); }
    double Rms() const {
        double sum = 0;
        int n = 0;
        for (size_t i = 0; i < samples_.size(); ++i) {
            if (weight_[i] <= 0) continue;
            const Pixel r = Residual(s_, i);
            sum += r.x * r.x + r.y * r.y;
            ++n;
        }
        return n ? std::sqrt(sum / n) : 0;
    }

private:
    struct Row { double u, v, x, y; };
    Angles At(size_t i) const { return {samples_[i].gimbal.yaw, samples_[i].gimbal.pitch}; }
    Row Flat(size_t i) const {
        const Angles g = At(i);
        return {std::remainder(g.yaw - At(0).yaw, 1.0) * kTau * std::cos(g.pitch * kTau), g.pitch * kTau,
                samples_[i].pixel.x - s_.m.cx, samples_[i].pixel.y - s_.m.cy};
    }
    Pixel Residual(const State& s, size_t i) const {
        const auto p = s.m.Project(s.target, At(i));
        if (!p) return {1e4, 1e4};
        return {p->x - samples_[i].pixel.x, p->y - samples_[i].pixel.y};
    }

    // Weights from the present residuals: noise level from the median, none at
    // all for what is far out (Tukey).
    void Reweigh() {
        std::vector<double> r;
        for (size_t i = 0; i < samples_.size(); ++i) {
            const Pixel p = Residual(s_, i);
            r.push_back(std::hypot(p.x, p.y));
        }
        sigma_ = std::max(0.3, Median(r) / 1.177);   // median of a 2D normal distribution
        for (size_t i = 0; i < r.size(); ++i) {
            const double t = r[i] / (6 * sigma_);
            const Pose& g = samples_[i].gimbal;
            const double slow = 1 / (1 + (g.yaw_vel * g.yaw_vel + g.pitch_vel * g.pitch_vel) / (kSpeedScale * kSpeedScale));
            weight_[i] = t < 1 ? (1 - t * t) * (1 - t * t) * slow : 0;
        }
    }

    double Value(const State& s, Param p) const {
        switch (p) {
            case kMountPitch: return s.m.mount_pitch;
            case kMountYaw: return s.m.mount_yaw;
            case kCx: return s.m.cx;
            case kCy: return s.m.cy;
            case kK1: return s.m.distortion[0];
            default: return 0;
        }
    }

    double Cost(const State& s, const std::vector<Param>& params) const {
        double sum = 0;
        for (size_t i = 0; i < samples_.size(); ++i) {
            if (weight_[i] <= 0) continue;
            const Pixel r = Residual(s, i);
            sum += weight_[i] * (r.x * r.x + r.y * r.y) / (sigma_ * sigma_);
        }
        for (Param p : params)
            if (priors_[p].sd > 0) sum += std::pow((Value(s, p) - priors_[p].value) / priors_[p].sd, 2);
        return sum;
    }

    void Normal(const std::vector<Param>& params, Matrix* h, std::vector<double>* g) const {
        static constexpr double kStep[kParams] = {1e-5, 1e-3, 1e-6, 1e-6, 1e-3, 1e-3, 1e-2, 1e-2, 1e-5};
        const size_t n = params.size();
        std::vector<State> up(n, s_), down(n, s_);
        for (size_t j = 0; j < n; ++j) {
            up[j].Add(params[j], kStep[params[j]]);
            down[j].Add(params[j], -kStep[params[j]]);
        }
        std::vector<Pixel> d(n);
        for (size_t i = 0; i < samples_.size(); ++i) {
            if (weight_[i] <= 0) continue;
            const Pixel r = Residual(s_, i);
            for (size_t j = 0; j < n; ++j) {
                const Pixel a = Residual(up[j], i), b = Residual(down[j], i);
                d[j] = {(a.x - b.x) / (2 * kStep[params[j]]), (a.y - b.y) / (2 * kStep[params[j]])};
            }
            const double w = weight_[i] / (sigma_ * sigma_);
            for (size_t j = 0; j < n; ++j) {
                (*g)[j] += w * (d[j].x * r.x + d[j].y * r.y);
                for (size_t k = 0; k < n; ++k) (*h)[j][k] += w * (d[j].x * d[k].x + d[j].y * d[k].y);
            }
        }
        for (size_t j = 0; j < n; ++j) {
            const Prior& p = priors_[params[j]];
            if (p.sd <= 0) continue;
            (*g)[j] += (Value(s_, params[j]) - p.value) / (p.sd * p.sd);
            (*h)[j][j] += 1 / (p.sd * p.sd);
        }
    }

    const std::vector<MotionSample>& samples_;
    State s_;
    Prior priors_[kParams];
    double half_diagonal2_ = 1;
    double sigma_ = 1;
    std::vector<double> weight_;
    Matrix covariance_;
};

// Whether some looks are so far from the middle that a straight lens doesn't
// explain them. In the 640x480 in the middle it does.
bool DistortionShows(const std::vector<MotionSample>& samples, const CameraModel& m) {
    const double far = 0.4 * std::hypot(m.width, m.height) / 2;
    return std::count_if(samples.begin(), samples.end(), [&](const MotionSample& s) {
        return std::hypot(s.pixel.x - m.width / 2.0, s.pixel.y - m.height / 2.0) > far;
    }) >= 5;
}

// Whether the object was seen in all four outer parts of the full sensor.
bool ReachesEdges(const std::vector<MotionSample>& samples, const CameraModel& m) {
    int left = 0, right = 0, top = 0, bottom = 0;
    for (const MotionSample& s : samples) {
        left += s.pixel.x < 0.2 * m.width;
        right += s.pixel.x > 0.8 * m.width;
        top += s.pixel.y < 0.3 * m.height;
        bottom += s.pixel.y > 0.7 * m.height;
    }
    return samples.size() >= 40 && std::min({left, right, top, bottom}) >= 4;
}

std::string Format(const char* format, double a, double b = 0) {
    char text[300];
    std::snprintf(text, sizeof text, format, a, b);
    return text;
}

}  // namespace

MotionFit SolveMotion(const std::vector<MotionSample>& samples, const CameraModel& start, bool keep_lens) {
    MotionFit fit;
    fit.model = start;
    if (samples.size() < kMinSamples) {
        fit.error = "too few samples";
        return fit;
    }
    CameraModel from = start;
    from.mount_yaw = from.mount_pitch = from.mount_roll = 0;
    if (!keep_lens) {
        from.fy = from.fx;
        from.cx = (start.width - 1) / 2.0;
        from.cy = (start.height - 1) / 2.0;
        from.distortion = {};
    }
    const char* const kNoRange = "the object hardly moved in the picture: move the gimbal further";
    Solver s(samples, from);
    if (!s.Start(keep_lens)) {
        fit.error = kNoRange;
        return fit;
    }
    std::vector<Param> params{kRoll, kTargetYaw, kTargetPitch};
    if (!keep_lens) params.push_back(kFocal);
    bool solved = s.Solve(params);
    params.insert(params.end(), {kMountPitch, kMountYaw});
    fit.edges_solved = !keep_lens && ReachesEdges(samples, start);
    if (!keep_lens && DistortionShows(samples, start)) params.insert(params.end(), {kCx, kCy, kK1});
    solved = solved && s.Solve(params);
    if (!solved) {
        fit.error = kNoRange;
        return fit;
    }

    fit.model = s.state().m;
    fit.rms_px = s.Rms();
    fit.used = s.used();
    fit.outliers = static_cast<int>(samples.size()) - fit.used;
    fit.roll_sd = s.Sd(0);
    fit.focal_sd = keep_lens ? 0 : s.Sd(3);

    // A checkerboard's focal length that doesn't fit the movement: say so
    // instead of blaming the object.
    if (keep_lens) {
        const MotionFit free = SolveMotion(samples, start, false);
        if (free.ok && std::abs(free.model.fx / start.fx - 1) > kMaxFocalChange) {
            fit.error = Format("the picture moves as if the focal length were %.0f px, the checkerboard gave %.0f px: the "
                               "object is too near (take one at 10 m or more), or the lens was changed",
                               free.model.fx, start.fx);
            return fit;
        }
    }
    const double max_rms = 1 + kMaxErrorRev * kTau * fit.model.fx;
    if (fit.used < kMinInliers * samples.size() || fit.rms_px > max_rms) {
        fit.error = Format("the picture doesn't move as the gimbal does (error %.1f px): did the object move, or the tracker "
                           "jump to another one?", fit.rms_px);
        return fit;
    }
    if (!(fit.focal_sd < kMaxFocalSd) || !(fit.roll_sd < kMaxRollSd)) {
        fit.error = kNoRange;
        return fit;
    }
    if (!LensIsUsable(fit.model)) {
        fit.error = "the result makes no sense for the whole picture; try again with more of it covered";
        return fit;
    }
    fit.model.mount_roll = std::remainder(fit.model.mount_roll, 360.0);
    fit.model.mount_known = true;
    if (!keep_lens) {
        fit.model.source = "motion";
        fit.model.error_px = fit.rms_px;
    }
    fit.ok = true;
    return fit;
}

}  // namespace turret
