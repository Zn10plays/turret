#include "turret/motion/position_guard.h"

#include <fcntl.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>

#include "turret/core/log.h"

namespace turret {
namespace {

// Same place: more than encoder noise and settling, far less than 1/8 rev.
constexpr double kSameRev = 0.02;
constexpr double kRestRev = 0.005;   // moved less than this = at rest
constexpr auto kRestTime = std::chrono::seconds(1);

bool Finite(AxisPair p) { return std::isfinite(p.yaw) && std::isfinite(p.pitch); }

bool Near(AxisPair a, AxisPair b, double tolerance) {
    return std::abs(a.yaw - b.yaw) <= tolerance && std::abs(a.pitch - b.pitch) <= tolerance;
}

std::string Degrees(double rev) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.1f°", rev * 360);
    return buf;
}

std::optional<AxisPair> Load(const std::string& file) {
    std::ifstream in(file);
    AxisPair p;
    std::string end;
    if (in >> p.yaw >> p.pitch >> end && end == "end" && Finite(p)) return p;
    return std::nullopt;
}

void SyncFolder(const std::filesystem::path& dir) {
    const int fd = ::open(dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (fd < 0) return;
    ::fsync(fd);
    ::close(fd);
}

bool Write(const std::string& file, AxisPair p) {
    char text[96];
    const int n = std::snprintf(text, sizeof text, "%.6f %.6f end\n", p.yaw, p.pitch);
    const std::string tmp = file + ".new";
    const int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) return false;
    bool ok = ::write(fd, text, n) == n && ::fsync(fd) == 0;
    ok = ::close(fd) == 0 && ok;
    return ok && ::rename(tmp.c_str(), file.c_str()) == 0;
}

}  // namespace

PositionGuard::PositionGuard(const std::string& file, bool enabled)
    : file_(enabled ? file : ""), enabled_(enabled) {
    if (file_.empty()) return;
    std::error_code ec;
    std::filesystem::create_directories(std::filesystem::path(file_).parent_path(), ec);
    known_ = Load(file_);
    saved_ = known_.has_value();
    writer_ = std::thread(&PositionGuard::Writer, this);
}

PositionGuard::~PositionGuard() {
    if (!writer_.joinable()) return;
    {
        std::lock_guard<std::mutex> l(m_);
        stop_ = true;
    }
    cv_.notify_all();
    writer_.join();
}

void PositionGuard::Opened(AxisPair now) {
    if (!enabled_ || !reason_.empty()) return;
    if (!known_) return Lost("The position has not been confirmed since the axes last moved");
    if (Near(*known_, now, kSameRev)) {
        rest_since_.reset();
        return;
    }
    const bool yaw = std::abs(known_->yaw - now.yaw) > kSameRev;
    Lost(std::string(yaw ? "Yaw" : "Pitch") + " was at " + Degrees(yaw ? known_->yaw : known_->pitch) +
         " when last seen and reads " + Degrees(yaw ? now.yaw : now.pitch) + " now");
}

void PositionGuard::Lost(const std::string& why) {
    if (!enabled_) return;
    if (reason_ != why) LOG_WARN("motion") << "position needs confirming: " << why;
    reason_ = why;
    known_.reset();
    rest_since_.reset();
    Save(std::nullopt);
}

void PositionGuard::Track(Clock::time_point t, bool armed, AxisPair now) {
    if (!enabled_ || !reason_.empty()) return;
    known_ = now;
    if (armed || !rest_since_ || !Near(rest_, now, kRestRev)) {
        // The first look after connecting is not a movement.
        if (armed || rest_since_) Save(std::nullopt);
        rest_ = now;
        rest_since_ = t;
    } else if (!saved_ && t - *rest_since_ >= kRestTime) {
        Save(now);
    }
}

void PositionGuard::Closing(bool at_rest, AxisPair now) {
    if (!enabled_ || !reason_.empty() || !Finite(now)) return;
    known_ = now;
    if (at_rest) Save(now);
}

bool PositionGuard::Confirm(AxisPair seen, AxisPair now) {
    if (!enabled_ || reason_.empty()) return true;
    if (!Finite(now) || !Finite(seen) || !Near(seen, now, kSameRev)) return false;
    LOG_INFO("motion") << "position confirmed: yaw " << Degrees(now.yaw) << ", pitch " << Degrees(now.pitch);
    reason_.clear();
    known_ = now;
    rest_since_.reset();
    return true;
}

// Only hands over: the disk may take long.
void PositionGuard::Save(std::optional<AxisPair> p) {
    if (file_.empty() || (!p && !saved_)) return;
    saved_ = p.has_value();
    {
        std::lock_guard<std::mutex> l(m_);
        to_save_ = p;
        pending_ = true;
    }
    cv_.notify_all();
}

void PositionGuard::Writer() {
    bool warned = false;
    std::unique_lock<std::mutex> l(m_);
    while (true) {
        cv_.wait(l, [this] { return pending_ || stop_; });
        if (!pending_) return;
        const std::optional<AxisPair> p = to_save_;
        pending_ = false;
        l.unlock();
        const bool ok = p && Write(file_, *p);
        // Better unknown than out of date. Works on a full disk too.
        if (!ok) ::unlink(file_.c_str());
        SyncFolder(std::filesystem::path(file_).parent_path());
        if (p && !ok && !warned) {
            warned = true;
            LOG_WARN("motion") << "cannot write " << file_
                               << "; the position must be confirmed after every restart";
        }
        l.lock();
    }
}

}  // namespace turret
