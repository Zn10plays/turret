#include "turret/motion/position_guard.h"

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>

#include "turret/core/log.h"

namespace turret {
namespace {

// In the file, instead of a position.
constexpr char kLost[] = "lost", kUnknown[] = "?";

// Same place: more than encoder noise and settling, far less than one step.
constexpr double kSameRev = 0.02, kSameSteps = 0.2;
constexpr double kRestRev = 0.005;   // moved less than this = at rest
constexpr auto kRestTime = std::chrono::seconds(1);

bool Finite(AxisPair p) { return std::isfinite(p.yaw) && std::isfinite(p.pitch); }

bool Near(AxisPair a, AxisPair b, double tolerance) {
    return std::abs(a.yaw - b.yaw) <= tolerance && std::abs(a.pitch - b.pitch) <= tolerance;
}

bool Same(double a, double b, double step) { return std::abs(a - b) <= std::min(kSameRev, kSameSteps * step); }

std::string Text(AxisPair p) {
    char text[96];
    std::snprintf(text, sizeof text, "%.6f %.6f end\n", p.yaw, p.pitch);
    return text;
}

std::string Degrees(double rev) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.1f°", rev * 360);
    return buf;
}

void SyncFolder(const std::filesystem::path& dir) {
    const int fd = ::open(dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (fd < 0) return;
    ::fsync(fd);
    ::close(fd);
}

bool Write(const std::string& file, const std::string& text) {
    const std::string tmp = file + ".new";
    const int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) return false;
    bool ok = ::write(fd, text.data(), text.size()) == static_cast<ssize_t>(text.size()) && ::fsync(fd) == 0;
    ok = ::close(fd) == 0 && ok;
    return ok && ::rename(tmp.c_str(), file.c_str()) == 0;
}

}  // namespace

PositionGuard::PositionGuard(const std::string& file, bool enabled, const AxisConfig& yaw,
                             const AxisConfig& pitch)
    : file_(enabled ? file : ""), enabled_(enabled) {
    yaw_.name = "Yaw";
    yaw_.step = 1.0 / yaw.gear_ratio;
    yaw_.starts_near_zero = yaw.starts_near_zero;
    pitch_.name = "Pitch";
    pitch_.step = 1.0 / pitch.gear_ratio;
    pitch_.starts_near_zero = pitch.starts_near_zero;
    if (file_.empty()) return;
    std::error_code ec;
    std::filesystem::create_directories(std::filesystem::path(file_).parent_path(), ec);
    Load();
    writer_ = std::thread(&PositionGuard::Writer, this);
}

void PositionGuard::Load() {
    std::ifstream in(file_);
    saved_ = in.is_open();
    std::string yaw, pitch, end;
    if (!(in >> yaw >> pitch >> end) || end != "end") return;
    const auto take = [](Axis& axis, const std::string& word) {
        if (word == kLost) axis.why = axis.name + " was never confirmed after its position had become doubtful";
        char* rest = nullptr;
        const double value = std::strtod(word.c_str(), &rest);
        if (rest != word.c_str() && *rest == '\0' && std::isfinite(value)) axis.known = value;
    };
    take(yaw_, yaw);
    take(pitch_, pitch);
    reason_ = Doubts();  // the file says so already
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
    if (!enabled_) return;
    Check(yaw_, now.yaw);
    Check(pitch_, now.pitch);
    opened_ = true;
    rest_since_.reset();
    Update();
}

// The motors have just been connected.
void PositionGuard::Check(Axis& axis, double now) {
    if (!axis.why.empty()) return;  // only Confirm() settles it
    if (axis.known && Same(*axis.known, now, axis.step)) return;
    if (!opened_ && axis.starts_near_zero && std::abs(now) < axis.step / 2) {
        if (axis.known) {
            LOG_INFO("motion") << axis.name << " was at " << Degrees(*axis.known) << " when last seen; "
                               << Degrees(now) << " is taken as right, it starts near zero";
        }
        axis.known = now;
        return;
    }
    axis.why = !axis.known ? axis.name + " has not been confirmed since it last moved"
                           : axis.name + " was at " + Degrees(*axis.known) + " when last seen and reads " +
                                 Degrees(now) + " now";
}

void PositionGuard::Lost(const PositionLost& why) {
    if (!enabled_ || why.empty()) return;
    if (!why.yaw.empty()) yaw_.why = why.yaw;
    if (!why.pitch.empty()) pitch_.why = why.pitch;
    rest_since_.reset();
    Update();
}

std::string PositionGuard::Doubts() const {
    return yaw_.why + (yaw_.why.empty() || pitch_.why.empty() ? "" : "; ") + pitch_.why;
}

void PositionGuard::Update() {
    const std::string doubts = Doubts();
    if (doubts == reason_) return;
    reason_ = doubts;
    LOG_WARN("motion") << "position needs confirming: " << reason_;
    for (Axis* a : {&yaw_, &pitch_}) if (!a->why.empty()) a->known.reset();
    const auto word = [](const Axis& a) { return a.why.empty() ? kUnknown : kLost; };
    Save(std::string(word(yaw_)) + " " + word(pitch_) + " end\n");
}

void PositionGuard::Track(Clock::time_point t, bool armed, AxisPair now) {
    if (!enabled_) return;
    if (yaw_.why.empty()) yaw_.known = now.yaw;
    if (pitch_.why.empty()) pitch_.known = now.pitch;
    if (!reason_.empty()) return;
    if (armed || !rest_since_ || !Near(rest_, now, kRestRev)) {
        // The first look after connecting is not a movement.
        if (armed || rest_since_) Save("");
        rest_ = now;
        rest_since_ = t;
    } else if (!at_rest_saved_ && t - *rest_since_ >= kRestTime) {
        Save(Text(now));
        at_rest_saved_ = true;
    }
}

void PositionGuard::Closing(bool at_rest, AxisPair now) {
    if (!enabled_ || !Finite(now)) return;
    if (yaw_.why.empty()) yaw_.known = now.yaw;
    if (pitch_.why.empty()) pitch_.known = now.pitch;
    if (at_rest && reason_.empty()) Save(Text(now));
}

bool PositionGuard::Confirm(AxisPair seen, AxisPair now) {
    if (!enabled_ || reason_.empty()) return true;
    if (!Finite(now) || !Finite(seen) || !Same(seen.yaw, now.yaw, yaw_.step) ||
        !Same(seen.pitch, now.pitch, pitch_.step)) return false;
    LOG_INFO("motion") << "position confirmed: yaw " << Degrees(now.yaw) << ", pitch " << Degrees(now.pitch);
    reason_.clear();
    yaw_.why.clear();
    pitch_.why.clear();
    yaw_.known = now.yaw;
    pitch_.known = now.pitch;
    rest_since_.reset();
    return true;
}

// Only hands over: the disk may take long.
void PositionGuard::Save(const std::string& text) {
    at_rest_saved_ = false;
    if (file_.empty() || (text.empty() && !saved_)) return;
    saved_ = !text.empty();
    {
        std::lock_guard<std::mutex> l(m_);
        to_save_ = text;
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
        const std::string text = to_save_;
        pending_ = false;
        l.unlock();
        const bool ok = !text.empty() && Write(file_, text);
        // Better unknown than out of date. Works on a full disk too.
        if (!ok) ::unlink(file_.c_str());
        SyncFolder(std::filesystem::path(file_).parent_path());
        if (!text.empty() && !ok && !warned) {
            warned = true;
            LOG_WARN("motion") << "cannot write " << file_
                               << "; the position must be confirmed after every restart";
        }
        l.lock();
    }
}

}  // namespace turret
