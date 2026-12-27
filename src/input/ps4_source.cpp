#include "turret/input/ps4_source.h"

#include <dirent.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <map>
#include <memory>

#include "turret/core/log.h"

namespace turret {
namespace {

using std::chrono::milliseconds;

constexpr int kPollMs = 50;
// The reading thread must have come round within this time for the sticks and
// R2 to count, e.g. if a callback blocks it.
constexpr auto kStale = milliseconds(250);
// Out of range or an empty battery: Bluetooth takes many seconds to say so. The
// motion sensors stop at once.
constexpr auto kSilent = milliseconds(300);
// Without motion sensors a stick or R2 counts this long after the last change.
constexpr auto kUnchanged = milliseconds(1000);
// After a gap, button presses from before it may still come in.
constexpr auto kCatchUp = milliseconds(100);
constexpr int kSensorLooks = 10;

// L2 and R2 do not always come back to their very end, nor reach the other.
constexpr double kTriggerDeadzone = 0.05, kTriggerFull = 0.95;
constexpr double kL2Down = 0.5, kL2Up = 0.35;

constexpr size_t kLongBits = 8 * sizeof(unsigned long);
template <size_t N>
bool HasBit(const unsigned long (&bits)[N], int bit) {
    return (bits[bit / kLongBits] >> (bit % kLongBits)) & 1ul;
}

// Looks through /dev/input. Remembers the nodes that are something else, so
// that looking every second does not keep opening them.
class Ps4Finder {
public:
    int operator()(std::string* name) {
        DIR* dir = ::opendir("/dev/input");
        if (!dir) return -1;
        int found = -1;
        std::map<std::string, Stamp> others;
        while (const dirent* e = ::readdir(dir)) {
            const std::string file = e->d_name;
            if (found >= 0 || file.rfind("event", 0) != 0) continue;
            const std::string path = "/dev/input/" + file;
            struct stat st = {};
            if (::stat(path.c_str(), &st) != 0) continue;
            const Stamp stamp{st.st_ino, st.st_ctim.tv_sec, st.st_ctim.tv_nsec};
            const auto known = others_.find(path);
            if (known != others_.end() && known->second == stamp) {
                others.insert(*known);
                continue;
            }
            const int fd = ::open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
            if (fd < 0) {  // not remembered: udev may still be setting it up
                if (errno == EACCES && !warned_) {
                    warned_ = true;
                    LOG_WARN("ps4") << "no permission to read " << path
                                    << " (run as root or join the 'input' group)";
                }
                continue;
            }
            if (Matches(fd, name)) {
                found = fd;
            } else {
                ::close(fd);
                others[path] = stamp;
            }
        }
        ::closedir(dir);
        others_.swap(others);
        return found;
    }

private:
    struct Stamp {
        ino_t inode;
        time_t s;
        long ns;
        bool operator==(const Stamp& o) const { return inode == o.inode && s == o.s && ns == o.ns; }
    };

    static bool Matches(int fd, std::string* name) {
        char text[256] = {};
        unsigned long abs[ABS_MAX / kLongBits + 1] = {}, keys[KEY_MAX / kLongBits + 1] = {};
        if (::ioctl(fd, EVIOCGNAME(sizeof(text) - 1), text) < 0 ||
            ::ioctl(fd, EVIOCGBIT(EV_ABS, sizeof(abs)), abs) < 0 ||
            ::ioctl(fd, EVIOCGBIT(EV_KEY, sizeof(keys)), keys) < 0) {
            return false;
        }
        *name = text;
        return IsPs4Gamepad(text, HasBit(abs, ABS_X), HasBit(abs, ABS_RX), HasBit(keys, BTN_SOUTH));
    }

    std::map<std::string, Stamp> others_;
    bool warned_ = false;
};

std::string Uniq(int fd) {
    char text[256] = {};
    return ::ioctl(fd, EVIOCGUNIQ(sizeof(text) - 1), text) < 0 ? "" : text;
}

// The driver gives all nodes of a controller its Bluetooth address.
int FindMotionSensors(int gamepad_fd) {
    const std::string address = Uniq(gamepad_fd);
    if (address.empty()) return -1;
    DIR* dir = ::opendir("/dev/input");
    if (!dir) return -1;
    int found = -1;
    while (const dirent* e = ::readdir(dir)) {
        const std::string file = e->d_name;
        if (found >= 0 || file.rfind("event", 0) != 0) continue;
        const int fd = ::open(("/dev/input/" + file).c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) continue;
        char name[256] = {};
        if (::ioctl(fd, EVIOCGNAME(sizeof(name) - 1), name) >= 0 && std::strstr(name, "Motion Sensors") &&
            Uniq(fd) == address) {
            found = fd;
        } else {
            ::close(fd);
        }
    }
    ::closedir(dir);
    return found;
}

// Empties `fd`. 1: there was something, 0: nothing, -1: the device is gone.
int Drain(int fd) {
    input_event events[64];
    int result = 0;
    for (int i = 0; i < 16; ++i) {
        const ssize_t n = ::read(fd, events, sizeof(events));
        if (n > 0) { result = 1; continue; }
        if (n < 0 && errno == EINTR) continue;
        return n < 0 && errno == EAGAIN ? result : -1;
    }
    return result;
}

}  // namespace

bool IsPs4Gamepad(const std::string& name, bool has_abs_x, bool has_abs_rx, bool has_btn_south) {
    const bool named = name.find("Wireless Controller") != std::string::npos ||
                       name.find("Sony Interactive") != std::string::npos ||
                       name.find("DualShock 4") != std::string::npos;
    return named && has_abs_x && has_abs_rx && has_btn_south;
}

// ---------------------------------------------------------------------
// Ps4Pad
// ---------------------------------------------------------------------

double Ps4Pad::Calibration::Normalize(int raw) const {
    if (max <= min) return 0.0;
    const double center = (min + max) / 2.0, span = (max - min) / 2.0;
    return std::clamp((raw - center) / span, -1.0, 1.0);
}

double Ps4Pad::Calibration::Pressed(int raw) const {
    if (max <= min) return 0.0;
    const double x = (static_cast<double>(raw) - min) / (static_cast<double>(max) - min);
    return std::clamp((x - kTriggerDeadzone) / (kTriggerFull - kTriggerDeadzone), 0.0, 1.0);
}

void Ps4Pad::SetR2(int raw) {
    trigger_ = r2_.Pressed(raw);
    if (trigger_ == 0) trigger_ready_ = true;
}

void Ps4Pad::SetL2(int raw, bool notify) {
    const double x = l2_.Pressed(raw);
    Set(Button::L2, x > (down(Button::L2) ? kL2Up : kL2Down), notify);
}

void Ps4Pad::Set(Button b, bool down, bool notify) {
    bool& now = down_[static_cast<int>(b)];
    if (now == down) return;
    now = down;
    if (down && notify && on_press_) on_press_(b);
}

bool Ps4Pad::HandleEvent(const input_event& e) {
    if (e.type == EV_SYN) {
        if (e.code == SYN_DROPPED) dropped_ = true;
        // The rest of the interrupted packet is worthless; re-read after it.
        return dropped_ && e.code == SYN_REPORT;
    }
    if (dropped_) return false;

    if (e.type == EV_KEY) {
        const bool down = e.value != 0;
        switch (e.code) {
            case BTN_SOUTH: Set(Button::Cross, down, true); break;
            case BTN_EAST: Set(Button::Circle, down, true); break;
            case BTN_WEST: Set(Button::Square, down, true); break;
            case BTN_NORTH: Set(Button::Triangle, down, true); break;
            case BTN_TL: Set(Button::L1, down, true); break;
            case BTN_TR: Set(Button::R1, down, true); break;
            case BTN_START: Set(Button::Options, down, true); break;
            // BTN_TR2 and BTN_TL2 say the same as ABS_RZ and ABS_Z, only coarser.
        }
    } else if (e.type == EV_ABS) {
        switch (e.code) {
            case ABS_Y: pitch_ = -left_y_.Normalize(e.value); break;  // evdev: up = min
            case ABS_RX: yaw_ = right_x_.Normalize(e.value); break;
            case ABS_RZ: SetR2(e.value); break;
            case ABS_Z: SetL2(e.value, true); break;
            case ABS_HAT0X:
                Set(Button::Left, e.value < 0, true);
                Set(Button::Right, e.value > 0, true);
                break;
            case ABS_HAT0Y:
                Set(Button::Up, e.value < 0, true);
                Set(Button::Down, e.value > 0, true);
                break;
        }
    }
    return false;
}

void Ps4Pad::Sync(const Snapshot& s) {
    dropped_ = false;
    pitch_ = -left_y_.Normalize(s.left_y);
    yaw_ = right_x_.Normalize(s.right_x);
    SetR2(s.r2);
    SetL2(s.l2, false);
    Set(Button::Cross, s.cross, false);
    Set(Button::Circle, s.circle, true);
    Set(Button::Square, s.square, false);
    Set(Button::Triangle, s.triangle, false);
    Set(Button::L1, s.l1, false);
    Set(Button::R1, s.r1, false);
    Set(Button::Options, s.options, true);
    Set(Button::Left, s.hat_x < 0, false);
    Set(Button::Right, s.hat_x > 0, false);
    Set(Button::Up, s.hat_y < 0, false);
    Set(Button::Down, s.hat_y > 0, false);
}

void Ps4Pad::Reset() {
    yaw_ = pitch_ = trigger_ = 0;
    trigger_ready_ = false;
    dropped_ = false;
    std::fill(std::begin(down_), std::end(down_), false);
}

// ---------------------------------------------------------------------
// Ps4Source
// ---------------------------------------------------------------------

Ps4Source::Ps4Source(const TeleopConfig& teleop, MotionCommandQueue& commands, StateStore& state,
                     Ps4Callbacks callbacks)
    : teleop_(teleop), commands_(commands), store_(state), callbacks_(std::move(callbacks)),
      finder_(Ps4Finder()), sensor_finder_(FindMotionSensors) {
    pad_.OnPress([this](Ps4Pad::Button b) { Pressed(b); });
}

Ps4Source::~Ps4Source() { Stop(); }

void Ps4Source::SetFinder(Finder finder, milliseconds rescan) {
    finder_ = std::move(finder);
    rescan_ = rescan;
}

void Ps4Source::Start() {
    if (thread_.joinable()) return;
    stop_ = false;
    PublishStatus(false, "");
    thread_ = std::thread(&Ps4Source::Loop, this);
}

void Ps4Source::Stop() {
    {
        std::lock_guard<std::mutex> l(stop_m_);
        stop_ = true;
    }
    stop_cv_.notify_all();
    if (thread_.joinable()) thread_.join();
}

bool Ps4Source::WaitStopped(milliseconds t) {
    std::unique_lock<std::mutex> l(stop_m_);
    return stop_cv_.wait_for(l, t, [this] { return stop_.load(); });
}

SourceInput Ps4Source::Read(Clock::time_point now) {
    std::lock_guard<std::mutex> l(input_m_);
    SourceInput in = input_;
    if (now - alive_ > kStale) in.yaw_vel = in.pitch_vel = in.trigger = 0;
    return in;
}

void Ps4Source::PublishInput(bool connected, bool fresh) {
    SourceInput in;
    in.connected = connected;
    if (connected && fresh) {
        const double scale = pad_.down(Ps4Pad::Button::L1) ? teleop_.fine_scale : 1.0;
        in.yaw_vel = StickToVelocity(pad_.yaw(), teleop_.yaw, scale);
        in.pitch_vel = StickToVelocity(pad_.pitch(), teleop_.pitch, scale);
        in.trigger = pad_.trigger();
    }
    std::lock_guard<std::mutex> l(input_m_);
    input_ = in;
    alive_ = Clock::now();
}

void Ps4Source::PublishStatus(bool connected, const std::string& device) {
    Ps4Status s;
    s.enabled = true;
    s.connected = connected;
    s.device = device;
    store_.SetPs4(std::move(s));
}

void Ps4Source::Pressed(Ps4Pad::Button b) {
    using B = Ps4Pad::Button;
    if (late_ && b != B::Circle && b != B::Options) return;
    const auto push = [this](MotionCommand::Type type) {
        MotionCommand c;
        c.type = type;
        c.source = SourceId::Ps4;
        commands_.Push(c);
    };
    const auto nudge = [this](int dx, int dy) {
        if (callbacks_.on_nudge_roi) callbacks_.on_nudge_roi(dx * kRoiStep, dy * kRoiStep);
    };
    switch (b) {
        case B::Cross: push(MotionCommand::Type::Arm); break;
        case B::Circle:
        case B::Options: push(MotionCommand::Type::Disarm); break;
        case B::Triangle: push(MotionCommand::Type::Home); break;
        case B::Square: if (callbacks_.on_toggle_cameras) callbacks_.on_toggle_cameras(); break;
        case B::R1: if (callbacks_.on_snapshot) callbacks_.on_snapshot(); break;
        case B::L2: if (callbacks_.on_toggle_track) callbacks_.on_toggle_track(); break;
        case B::Left: nudge(-1, 0); break;
        case B::Right: nudge(1, 0); break;
        case B::Up: nudge(0, -1); break;
        case B::Down: nudge(0, 1); break;
        case B::L1:
        case B::Count: break;
    }
}

void Ps4Source::Loop() {
    pthread_setname_np(pthread_self(), "ps4");
    while (!stop_) {
        std::string name;
        const int fd = finder_(&name);
        if (fd >= 0) {
            LOG_INFO("ps4") << "connected: " << name;
            PublishStatus(true, name);
            ReadDevice(fd, name);
            ::close(fd);
            pad_.Reset();
            PublishInput(false);
            PublishStatus(false, "");
            if (!stop_) LOG_WARN("ps4") << "disconnected";
        }
        // Also after a disconnect, so the motion thread is sure to see it.
        if (WaitStopped(rescan_)) return;
    }
}

void Ps4Source::SyncFrom(int fd) {
    Ps4Pad::Calibration left_y, right_x, r2, l2;
    Ps4Pad::Snapshot s;
    const auto abs = [fd](int code, int* value, Ps4Pad::Calibration* cal) {
        input_absinfo info = {};
        if (::ioctl(fd, EVIOCGABS(code), &info) < 0) return;  // not evdev (tests): defaults
        *value = info.value;
        if (cal) *cal = {info.minimum, info.maximum};
    };
    abs(ABS_Y, &s.left_y, &left_y);
    abs(ABS_RX, &s.right_x, &right_x);
    abs(ABS_RZ, &s.r2, &r2);
    abs(ABS_Z, &s.l2, &l2);
    abs(ABS_HAT0X, &s.hat_x, nullptr);
    abs(ABS_HAT0Y, &s.hat_y, nullptr);
    unsigned long keys[KEY_MAX / kLongBits + 1] = {};
    if (::ioctl(fd, EVIOCGKEY(sizeof(keys)), keys) >= 0) {
        s.cross = HasBit(keys, BTN_SOUTH);
        s.circle = HasBit(keys, BTN_EAST);
        s.square = HasBit(keys, BTN_WEST);
        s.triangle = HasBit(keys, BTN_NORTH);
        s.l1 = HasBit(keys, BTN_TL);
        s.r1 = HasBit(keys, BTN_TR);
        s.options = HasBit(keys, BTN_START);
    }
    pad_.SetCalibration(left_y, right_x, r2, l2);
    pad_.Sync(s);
}

void Ps4Source::ReadDevice(int fd, const std::string& name) {
    SyncFrom(fd);
    PublishInput(true);
    pollfd pfd{fd, POLLIN, 0};
    input_event events[64];
    struct Closer {
        int fd = -1;
        ~Closer() { Close(); }
        void Close() { if (fd >= 0) ::close(fd); fd = -1; }
    } sensors;
    int looks = 0;
    bool beats = false, silent = false;
    Clock::time_point last_sign = Clock::now(), look_at = last_sign, late_until{};
    late_ = false;
    while (!stop_) {
        if (sensors.fd < 0 && looks < kSensorLooks && Clock::now() >= look_at) {
            sensors.fd = sensor_finder_(fd);  // may appear a little after the gamepad
            look_at = Clock::now() + rescan_;
            if (++looks == kSensorLooks && sensors.fd < 0) {
                LOG_WARN("ps4") << "no motion sensors found, so a lost link can't be told from a stick held still: "
                                   "what doesn't change counts for a second only";
            }
        }
        pfd.revents = 0;
        const int n = ::poll(&pfd, 1, kPollMs);
        if (n < 0 && errno != EINTR) return;
        size_t count = 0;
        if (n > 0) {
            // Read before looking at POLLHUP: a last Disarm may still be in there.
            const ssize_t bytes = ::read(fd, events, sizeof(events));
            if (bytes == 0) return;
            if (bytes < 0 && errno != EAGAIN && errno != EINTR) return;
            count = bytes > 0 ? static_cast<size_t>(bytes) / sizeof(input_event) : 0;
        }
        const int sensed = sensors.fd >= 0 ? Drain(sensors.fd) : 0;
        if (sensed > 0) beats = true;
        if (sensed < 0) { sensors.Close(); beats = false; }

        const auto now = Clock::now();
        const bool sign = count > 0 || sensed > 0;
        if (beats && sign && now - last_sign > kSilent) late_until = now + kCatchUp;
        if (sign) last_sign = now;
        late_ = now < late_until;
        for (size_t i = 0; i < count; ++i) {
            if (pad_.HandleEvent(events[i])) SyncFrom(fd);
        }
        if (n > 0 && count == 0 && (pfd.revents & (POLLHUP | POLLERR | POLLNVAL))) return;

        const bool was_silent = silent;
        silent = beats && now - last_sign > kSilent;
        if (silent != was_silent) {
            PublishStatus(!silent, silent ? "" : name);
            LOG_WARN("ps4") << (silent ? "no signal" : "signal is back");
        }
        PublishInput(!silent, beats || now - last_sign <= kUnchanged);
    }
}

}  // namespace turret
