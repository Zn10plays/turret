#include "turret/track/correlation.h"

#include <algorithm>
#include <cmath>

namespace turret::track {
namespace {

constexpr int N = Window::kSize;
constexpr double kSigma = 2.0;           // width of the wanted peak, cells
constexpr float kRegular = 0.01f;        // against frequencies the target doesn't have
constexpr float kMinDeviation = 1.0f;    // gray levels; less is not amplified
constexpr int kPeakHalf = 5;             // 11x11 around the peak is not sidelobe

}  // namespace

CorrelationFilter::CorrelationFilter()
    : hann_(N, N), input_(N, N), response_(N, N), wanted_(N, N), spectrum_(N, N), product_(N, N),
      numerator_(N, N), denominator_(N, N) {
    cv::Mat1f peak(N, N);
    const double tau = 2 * CV_PI;
    for (int y = 0; y < N; ++y) {
        for (int x = 0; x < N; ++x) {
            hann_(y, x) = static_cast<float>((0.5 - 0.5 * std::cos(tau * y / N)) * (0.5 - 0.5 * std::cos(tau * x / N)));
            const double dx = x - Window::kMid, dy = y - Window::kMid;
            peak(y, x) = static_cast<float>(std::exp(-(dx * dx + dy * dy) / (2 * kSigma * kSigma)));
        }
    }
    cv::dft(peak, wanted_, cv::DFT_COMPLEX_OUTPUT);
}

void CorrelationFilter::Transform(const Window& w) {
    // Cells outside the picture take the mean, so they say nothing.
    double sum = 0, sum2 = 0;
    for (int y = w.y0; y < w.y1; ++y) {
        const float* p = &w.v[size_t(y) * N];
        float s = 0, s2 = 0;
        for (int x = w.x0; x < w.x1; ++x) { s += p[x]; s2 += p[x] * p[x]; }
        sum += s;
        sum2 += s2;
    }
    const double n = std::max(1, (w.x1 - w.x0) * (w.y1 - w.y0));
    const float mean = static_cast<float>(sum / n);
    const float k = 1 / std::max(static_cast<float>(std::sqrt(std::max(sum2 / n - (sum / n) * (sum / n), 0.0))), kMinDeviation);
    for (int y = 0; y < N; ++y) {
        const float* p = &w.v[size_t(y) * N];
        const float* h = hann_[y];
        float* o = input_[y];
        if (y < w.y0 || y >= w.y1) { std::fill(o, o + N, 0.0f); continue; }
        for (int x = 0; x < N; ++x) o[x] = (p[x] - mean) * k * h[x];
        std::fill(o, o + w.x0, 0.0f);
        std::fill(o + w.x1, o + N, 0.0f);
    }
    cv::dft(input_, spectrum_, cv::DFT_COMPLEX_OUTPUT);
}

void CorrelationFilter::Learn(const Window& w, double rate) {
    Transform(w);
    const float r = learned_ ? static_cast<float>(rate) : 1.0f, keep = 1 - r;
    for (int y = 0; y < N; ++y) {
        const float *f = spectrum_.ptr<float>(y), *g = wanted_.ptr<float>(y);
        float *num = numerator_.ptr<float>(y), *den = denominator_[y];
        if (!learned_) { std::fill(num, num + 2 * N, 0.0f); std::fill(den, den + N, 0.0f); }
        for (int x = 0; x < N; ++x) {
            const float a = f[2 * x], b = f[2 * x + 1], c = g[2 * x], d = g[2 * x + 1];
            num[2 * x] = keep * num[2 * x] + r * (c * a + d * b);           // wanted * conj(f)
            num[2 * x + 1] = keep * num[2 * x + 1] + r * (d * a - c * b);
            den[x] = keep * den[x] + r * (a * a + b * b);
        }
    }
    learned_ = true;
}

CorrelationFilter::Match CorrelationFilter::Find(const Window& w) {
    Match m;
    if (!learned_ || w.empty()) return m;
    Transform(w);
    const float floor = kRegular * static_cast<float>(cv::sum(denominator_)[0] / (N * N)) + 1e-6f;
    for (int y = 0; y < N; ++y) {
        const float *f = spectrum_.ptr<float>(y), *num = numerator_.ptr<float>(y), *den = denominator_[y];
        float* o = product_.ptr<float>(y);
        for (int x = 0; x < N; ++x) {
            const float a = f[2 * x], b = f[2 * x + 1], c = num[2 * x], d = num[2 * x + 1];
            const float k = 1 / (den[x] + floor);
            o[2 * x] = (a * c - b * d) * k;
            o[2 * x + 1] = (a * d + b * c) * k;
        }
    }
    cv::dft(product_, response_, cv::DFT_INVERSE | cv::DFT_REAL_OUTPUT | cv::DFT_SCALE);

    int px = 1, py = 1;
    float best = -1e9f;
    for (int y = 1; y < N - 1; ++y) {
        const float* r = response_[y];
        for (int x = 1; x < N - 1; ++x) if (r[x] > best) { best = r[x]; px = x; py = y; }
    }
    double sum = 0, sum2 = 0;
    int n = 0;
    for (int y = 0; y < N; ++y) {
        const float* r = response_[y];
        const bool near_y = std::abs(y - py) <= kPeakHalf;
        float s = 0, s2 = 0;
        for (int x = 0; x < N; ++x) { s += r[x]; s2 += r[x] * r[x]; }
        n += N;
        if (near_y) {
            for (int x = std::max(px - kPeakHalf, 0); x <= std::min(px + kPeakHalf, N - 1); ++x) {
                s -= r[x]; s2 -= r[x] * r[x]; --n;
            }
        }
        sum += s;
        sum2 += s2;
    }
    const double mean = sum / n, dev = std::sqrt(std::max(sum2 / n - mean * mean, 1e-12));
    m.peak = best;
    m.psr = (best - mean) / dev;
    // Parabola through the peak and its neighbours.
    const auto top = [](float a, float b, float c) {
        const float bend = a - 2 * b + c;
        return bend < 0 ? std::clamp(0.5 * (a - c) / bend, -0.5, 0.5) : 0.0;
    };
    m.dx = px + top(response_(py, px - 1), best, response_(py, px + 1)) - Window::kMid;
    m.dy = py + top(response_(py - 1, px), best, response_(py + 1, px)) - Window::kMid;
    return m;
}

}  // namespace turret::track
