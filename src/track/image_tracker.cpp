#include "turret/track/image_tracker.h"

#include <algorithm>
#include <cmath>

namespace turret::track {
namespace {

// The target should cover this much of the 128. More without an outline: what
// surrounds it must not be the better part of what is recognised.
constexpr double kOutlineCells = 44, kPatchCells = 64;
constexpr double kMaxSize = Window::kMaxScale * kOutlineCells;   // pixels
constexpr double kMinWindow = 64;        // pixels: room to move for small targets
constexpr double kPlainSize = 40;        // pixels, assumed size of a target without outline
constexpr double kPsrLost = 6.5, kPsrSure = 14, kPsrFar = 9;
constexpr double kClear = 0.8;
constexpr double kDoubtful = 0.45;       // confidence: good enough to follow, not to learn from
constexpr double kScaleStep = 1.04;
constexpr double kLearnEvery = 0.024;    // s; the target changes no faster, and it costs a transform

double Smooth(double dt, double tau) { return 1 - std::exp(-std::max(dt, 0.0) / tau); }

}  // namespace

double ImageTracker::Cells() const { return has_outline_ ? kOutlineCells : kPatchCells; }

void ImageTracker::Choose(const GrayImage& image, double x, double y) {
    const double scale = std::clamp(std::max(size_ / Cells(), kMinWindow / Window::kSize),
                                    Window::kMinScale, Window::kMaxScale);
    ratio_ = scale / size_;
    Cut(image, x, y, scale, &window_);
    filter_.Learn(window_, 1);
}

bool ImageTracker::HasStructure(const GrayImage& image, double x, double y) {
    constexpr int kPart = Window::kSize / 8;
    Cut(image, x, y, size_ / Window::kSize, &window_);
    if (window_.empty()) return false;
    double part[8][8] = {}, mean = 0, spread = 0, noise = 0;
    for (int j = 0; j < Window::kSize; ++j) {
        for (int i = 0; i < Window::kSize; ++i) part[j / kPart][i / kPart] += window_.at(i, j) / (kPart * kPart);
    }
    for (auto& row : part) for (double v : row) mean += v / 64;
    for (auto& row : part) for (double v : row) spread += (v - mean) * (v - mean) / 64;
    for (int j = 0; j < Window::kSize; ++j) {
        for (int i = 0; i < Window::kSize; ++i) {
            const double d = window_.at(i, j) - part[j / kPart][i / kPart];
            noise += d * d / (Window::kSize * Window::kSize);
        }
    }
    return std::sqrt(spread) > std::max(2.0, 0.6 * std::sqrt(noise));
}

bool ImageTracker::Start(const GrayImage& image, double x, double y) {
    // An object is seen in windows larger than itself. A detail of it (a
    // reflection on a balloon) shows up in smaller ones, with less contrast.
    double best = 0, bx = x, by = y;
    size_ = 0;
    for (double scale = 0.375; scale < Window::kMaxScale; scale *= 1.7) {
        Cut(image, x, y, scale, &window_);
        // A click may miss a small target by a few pixels.
        const double reach = std::clamp(12 / scale, 2.0, 20.0);
        const Blob b = blobs_.Find(window_, Window::kMid, Window::kMid, reach, 1);
        // At the edge of the picture it is rather the sky or a wall.
        if (!b.found || b.cut_off || std::abs(b.contrast) < 1.25 * best) continue;
        best = std::abs(b.contrast);
        contrast_ = b.contrast;
        size_ = b.diameter() * scale;
        width_ = b.width * scale;
        height_ = b.height * scale;
        aspect_ = b.width / b.height;
        bx = window_.PictureX(b.x);
        by = window_.PictureY(b.y);
    }
    has_outline_ = size_ > 0;
    outlined_ = has_outline_ ? 1 : 0;
    if (!has_outline_) {
        // A patch around the point then, large enough to have something in it to
        // recognise.
        for (size_ = kPlainSize; !HasStructure(image, x, y); size_ *= 1.4) {
            if (size_ * 1.4 > kMaxSize) return false;
        }
        width_ = height_ = size_;
    }
    step_ = 0;
    grow_ = 1;
    unlearned_ = 0;
    Choose(image, bx, by);
    return true;
}

ImageTracker::Found ImageTracker::Look(const GrayImage& image, double x, double y, bool far) {
    Found f;
    const double scale = std::clamp(size_ * ratio_, Window::kMinScale, Window::kMaxScale);
    Cut(image, x, y, scale, &window_);
    if (window_.empty()) return f;
    CorrelationFilter::Match m = filter_.Find(window_);
    double cx = Window::kMid + m.dx, cy = Window::kMid + m.dy;
    const double cells = size_ / scale;
    f.confidence = std::clamp((m.psr - kPsrLost) / (kPsrSure - kPsrLost), 0.0, 1.0);
    f.width = width_;
    f.height = height_;
    f.sigma = std::max(0.5, 0.02 * size_) * (2 - f.confidence);
    grow_ = 1;

    const Blob b = blobs_.Find(window_, cx, cy, 0.3 * cells, 0.2 * cells);
    const double ratio = b.found ? b.diameter() / cells : 0;
    const bool same = b.found && !b.cut_off && b.contrast * contrast_ > 0 && ratio > 0.75 && ratio < 1.33 &&
                      std::hypot(b.x - cx, b.y - cy) < 0.4 * cells;
    // Coming closer or going away it keeps its shape. Something passing in front
    // takes away one side first; the rest is no measure of centre or size.
    bool whole = false;
    if (same) {
        f.aspect = b.width / b.height;
        whole = std::abs(std::log(f.aspect / aspect_)) < 0.12 + 1.5 / std::min(b.width, b.height);
    }
    // Without the outline it had, much else resembles it a little: the edge of
    // what it goes behind, for one. Better to carry on as predicted then.
    const bool sure = outlined_ < 0.5 || (same && whole) || f.confidence >= kClear;
    if (same && whole && has_outline_) {
        f.outline = true;
        f.x = window_.PictureX(b.x);
        f.y = window_.PictureY(b.y);
        f.width = b.width * scale;
        f.height = b.height * scale;
        f.confidence = std::max(f.confidence, m.psr > 0.7 * kPsrLost ? 0.6 : 0.3);
        f.sigma = 0.15 + 0.005 * size_;
        grow_ = ratio;
    } else {
        // Half outside the picture the filter still sees the rest of it.
        f.partly = cx - cells / 2 < window_.x0 || cx + cells / 2 > window_.x1 ||
                   cy - cells / 2 < window_.y0 || cy + cells / 2 > window_.y1;
        f.x = window_.PictureX(cx);
        f.y = window_.PictureY(cy);
        if (f.partly || (same && has_outline_)) f.sigma += 0.05 * size_;
        if (same && has_outline_) f.confidence = std::min(f.confidence, kDoubtful);   // partly hidden
    }
    f.ok = sure && (far ? m.psr > kPsrFar : f.confidence >= 0.2);
    if (f.x < -0.25 * size_ || f.y < -0.25 * size_ || f.x > image.width + 0.25 * size_ || f.y > image.height + 0.25 * size_) f.ok = false;
    if (!f.ok) f.confidence = 0;

    // Without an outline: is it larger or smaller by now?
    if (f.ok && !f.outline && !f.partly && !far && sure && f.confidence > kDoubtful && unlearned_ >= kLearnEvery) {
        const double k = larger_ ? kScaleStep : 1 / kScaleStep;
        Cut(image, f.x, f.y, std::clamp(scale * k, Window::kMinScale, Window::kMaxScale), &window_);
        const CorrelationFilter::Match other = filter_.Find(window_);
        if (other.peak > 1.01 * m.peak && other.psr > m.psr) grow_ = k;
        else larger_ = !larger_;
    }
    return f;
}

ImageTracker::Found ImageTracker::Find(const GrayImage& image, double x, double y, double radius, int places) {
    Found best = Look(image, x, y, false);
    if (best.ok || radius <= 0) { step_ = 0; return best; }
    // Rings of overlapping windows around the expected place, from the inside.
    const double pitch = 0.45 * Window::kSize * std::clamp(size_ * ratio_, Window::kMinScale, Window::kMaxScale);
    const int rings = std::clamp(static_cast<int>(std::ceil(radius / pitch)), 1, 12);
    const int all = 4 * rings * (rings + 1);
    int looked = 0;
    for (int tries = 0; tries < all && looked < places; ++tries) {
        int i = step_++ % all, ring = 1;
        while (i >= 8 * ring) i -= 8 * ring++;
        // Walk around the square ring.
        const int side = i / (2 * ring), along = i % (2 * ring) - ring;
        const int gx = side == 0 ? along : side == 1 ? ring : side == 2 ? -along : -ring;
        const int gy = side == 0 ? -ring : side == 1 ? along : side == 2 ? ring : -along;
        const double px = x + gx * pitch, py = y + gy * pitch;
        if (px < 0 || py < 0 || px >= image.width || py >= image.height) continue;
        ++looked;
        const Found f = Look(image, px, py, true);
        if (f.ok && f.confidence > best.confidence) best = f;
    }
    // Its size may have been measured for another place.
    if (best.ok && looked > 1) best = Look(image, best.x, best.y, false);
    return best;
}

void ImageTracker::Accept(const GrayImage& image, const Found& f, double dt) {
    // Things may turn round, but not as quickly as something passes in front.
    if (f.ok && f.aspect > 0) aspect_ *= std::pow(f.aspect / aspect_, Smooth(dt, 2.0));
    if (!f.ok || f.partly) return;
    // Partly hidden (an outline of the wrong shape) says nothing about that.
    if (f.outline || f.aspect == 0) outlined_ += Smooth(dt, 0.3) * ((f.outline ? 1 : 0) - outlined_);
    const bool due = unlearned_ >= kLearnEvery;    // before this picture: as in Look()
    unlearned_ += dt;
    const double before = size_;
    if (f.outline) {
        const double k = Smooth(dt, 0.08);
        size_ *= 1 + k * (grow_ - 1);
        width_ += k * (f.width - width_);
        height_ += k * (f.height - height_);
    } else {
        size_ *= grow_;
        width_ *= size_ / before;
        height_ *= size_ / before;
    }
    size_ = std::clamp(size_, 3.0, kMaxSize);
    // Never learn from a doubtful picture, it may show what hides the target.
    if (f.confidence <= kDoubtful || !due) return;
    // Its outline gone, it may be in front of something, or behind it.
    if (has_outline_ && !f.outline && f.confidence < kClear) return;
    const double rate = Smooth(unlearned_, f.outline ? 0.3 : has_outline_ ? 2.0 : 0.6);
    unlearned_ = 0;
    const double cells = 1 / ratio_;
    const bool small = size_ < kMinWindow / Window::kSize * Cells();
    const bool narrow = size_ * ratio_ < 0.7 * kMinWindow / Window::kSize;
    if (cells > 1.4 * Cells() || (cells < Cells() / 1.4 && !small) || narrow) {
        Choose(image, f.x, f.y);
        return;
    }
    Cut(image, f.x, f.y, std::clamp(size_ * ratio_, Window::kMinScale, Window::kMaxScale), &window_);
    filter_.Learn(window_, rate);
}

}  // namespace turret::track
