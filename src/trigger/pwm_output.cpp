#include "turret/trigger/pwm_output.h"

#include <dirent.h>
#include <fcntl.h>
#include <linux/gpio.h>
#include <poll.h>
#include <sched.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <time.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <vector>

#include "turret/core/log.h"

namespace turret {
namespace {

namespace fs = std::filesystem;
using WriteFn = decltype(PwmHardware::write);

constexpr int64_t kNsPerMs = 1000000;
constexpr int64_t kDeadmanNs = TriggerOutput::kDeadman.count() * kNsPerMs;
constexpr int kExitWaitMs = 500;
// Just below the motion loop (10); it does next to nothing.
constexpr int kHelperPriority = 9;
constexpr const char* kSetUp = "; run sudo deploy/setup-pi.sh, then reboot";

int64_t NowNs() {
    timespec t;
    ::clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000 * kNsPerMs + t.tv_nsec;
}

struct Message {
    int64_t sent_ns;
    int64_t duty_ns;
};

struct Fds {
    int duty = -1, enable = -1, dir = -1;
};

std::string Reason(int err) {
    std::string s = std::strerror(err);
    if (err == EACCES || err == EPERM) s += "; it needs root: start the turret service, or use sudo";
    return s;
}

// ---- Safe in the helper: no memory, no locks, no stdio ------------------

// 0, or errno.
int WriteNumber(WriteFn write, int fd, int64_t value) {
    char text[24];
    char* p = text + sizeof(text);
    *--p = '\n';
    do *--p = static_cast<char>('0' + value % 10); while (value /= 10);
    const size_t size = static_cast<size_t>(text + sizeof(text) - p);
    return write(fd, p, size, 0) == static_cast<ssize_t>(size) ? 0 : (errno ? errno : EIO);
}

int SwitchOff(WriteFn write, const Fds& fds) {
    const int duty = WriteNumber(write, fds.duty, 0);
    const int enable = WriteNumber(write, fds.enable, 0);
    return duty && enable ? duty : 0;  // either one stops the motor
}

// Every other descriptor would keep something of turretd's open after its death.
void KeepOnly(int a, int b, int c, int d) {
    int keep[] = {a, b, c, d};
    std::sort(std::begin(keep), std::end(keep));
    int next = 3;
    for (const int fd : keep) {
        if (fd < next) continue;
        if (fd > next) ::close_range(static_cast<unsigned>(next), static_cast<unsigned>(fd - 1), 0);
        next = fd + 1;
    }
    ::close_range(static_cast<unsigned>(next), ~0U, 0);
    const int null_fd = ::open("/dev/null", O_RDWR);
    for (int fd = 0; fd < 3; ++fd)
        if (!std::binary_search(std::begin(keep), std::end(keep), fd)) ::dup2(null_fd, fd);
    if (null_fd > 2) ::close(null_fd);
}

// Runs with all signals blocked: a Ctrl-C meant for turretd must not end it
// before it has switched off. It ends when turretd closes the socket or dies.
[[noreturn]] void RunHelper(int sock, Fds fds, int64_t max_duty_ns, WriteFn write) {
    ::prctl(PR_SET_NAME, "turret-trigger");
    KeepOnly(sock, fds.duty, fds.enable, fds.dir);
    sched_param param{};
    param.sched_priority = kHelperPriority;
    ::sched_setscheduler(0, SCHED_FIFO, &param);  // fails without root, works anyway

    Message last{0, 0};
    int64_t duty = 0;
    while (true) {
        int timeout_ms = -1;
        if (duty > 0) {
            timeout_ms = static_cast<int>(
                std::clamp<int64_t>((last.sent_ns + kDeadmanNs - NowNs()) / kNsPerMs + 1, 0, 1000));
        }
        pollfd p{sock, POLLIN, 0};
        ::poll(&p, 1, timeout_ms);
        bool gone = false;
        while (true) {
            Message m;
            const ssize_t n = ::recv(sock, &m, sizeof(m), MSG_DONTWAIT);
            if (n == sizeof(m)) { last = m; continue; }
            if (n < 0 && errno == EINTR) continue;
            gone = n == 0 || (n < 0 && errno != EAGAIN);
            break;
        }
        if (gone) ::_exit(SwitchOff(write, fds));
        // Judged by when it was sent: it may have waited here for long.
        const bool fresh = NowNs() - last.sent_ns < kDeadmanNs;
        const int64_t want = fresh ? std::clamp<int64_t>(last.duty_ns, 0, max_duty_ns) : 0;
        if (want == duty) continue;
        if (const int err = WriteNumber(write, fds.duty, want)) {
            SwitchOff(write, fds);
            ::_exit(err);
        }
        duty = want;
    }
}

// -------------------------------------------------------------------------

class PwmOutput : public TriggerOutput {
public:
    PwmOutput(const TriggerConfig& config, const PwmHardware& hw)
        : config_(config), write_(hw.write), period_ns_(std::llround(1e9 / config.frequency_hz)) {
        bool ok = false;
        try {
            ok = Prepare(hw) && StartHelper();
        } catch (const std::exception& e) {  // the file system
            Fail(e.what());
        }
        if (!ok) {
            LOG_WARN("trigger") << "not available: " << error_;
            Close();
            return;
        }
        LOG_INFO("trigger") << "PWM on GPIO" << config.pwm_gpio << ", " << config.frequency_hz << " Hz";
    }

    ~PwmOutput() override {
        if (sock_ >= 0) ::close(sock_);  // tells the helper to switch off and end
        for (int ms = 0; helper_ > 0 && ms < kExitWaitMs; ++ms) {
            Reap();
            if (helper_ > 0) ::usleep(1000);
        }
        if (helper_ > 0) {
            ::kill(helper_, SIGKILL);
            while (::waitpid(helper_, nullptr, 0) < 0 && errno == EINTR) {}
        }
        Close();
    }

    void Set(double value) override {
        if (problem_ == Problem::Setup) return;
        if (problem_ == Problem::Dead) return Reap();
        const double duty = TriggerDuty(config_, value);
        const Message m{NowNs(), DutyNs(duty)};
        if (::send(sock_, &m, sizeof(m), MSG_DONTWAIT | MSG_NOSIGNAL) == sizeof(m)) {
            problem_ = Problem::None;
            last_sent_ns_ = m.sent_ns;
            duty_ = duty;
            value_ = duty > 0 ? std::min(value, 1.0) : 0;
            return;
        }
        if (errno == EAGAIN || errno == EINTR) {
            if (problem_ == Problem::Hangs || m.sent_ns - last_sent_ns_ < kDeadmanNs) return;
            problem_ = Problem::Hangs;
        } else {
            problem_ = Problem::Dead;
        }
        // The helper can't do it any more.
        SwitchOffDuty();
        Reap();
    }

    TriggerStatus status() const override {
        TriggerStatus s;
        s.driver = "sysfs";
        s.available = problem_ == Problem::None;
        s.value = value_;
        s.duty = duty_;
        switch (problem_) {
            case Problem::None: break;
            case Problem::Setup: s.error = error_; break;
            case Problem::Hangs: s.error = "the trigger's helper process hangs"; break;
            case Problem::Dead:
                s.error = "the trigger's helper process ended";
                if (exit_code_ > 0) s.error += std::string(" (PWM: ") + std::strerror(exit_code_) + ")";
                s.error += "; restart the turret service";
                break;
        }
        return s;
    }

private:
    enum class Problem { None, Setup, Hangs, Dead };

    int64_t DutyNs(double duty) const { return std::llround(duty * static_cast<double>(period_ns_)); }

    bool Fail(const std::string& error) {
        problem_ = Problem::Setup;
        error_ = error;
        return false;
    }

    // The PWM block that serves GPIO12 and 13 sits at ..20c000 on every Pi up to
    // the 4. The number of its pwmchip depends on what else is there.
    static std::string FindChip(const std::string& pwm_class) {
        const std::string block = "20c000.pwm";
        std::error_code ec;
        for (const auto& e : fs::directory_iterator(pwm_class, ec)) {
            const std::string device = fs::read_symlink(e.path() / "device", ec).filename();
            if (device.size() >= block.size() &&
                device.compare(device.size() - block.size(), block.size(), block) == 0) {
                return e.path();
            }
        }
        return "";
    }

    // Numbers in the device tree are big-endian.
    static std::vector<int> ReadCells(const std::string& path) {
        std::ifstream f(path, std::ios::binary);
        std::vector<int> cells;
        unsigned char b[4];
        while (f.read(reinterpret_cast<char*>(b), 4)) cells.push_back(b[0] << 24 | b[1] << 16 | b[2] << 8 | b[3]);
        return cells;
    }

    // The overlay's default is another pin; then nothing would come out here.
    bool PinIsRouted(const std::string& device_tree) {
        const std::string node = device_tree + "/soc/gpio@7e200000/pwm_pins/";
        const std::vector<int> pins = ReadCells(node + "brcm,pins");
        const std::vector<int> functions = ReadCells(node + "brcm,function");
        if (pins.empty()) return true;  // set up in some other way
        const auto pin = std::find(pins.begin(), pins.end(), config_.pwm_gpio);
        if (pin == pins.end()) return false;
        const size_t i = std::min(static_cast<size_t>(pin - pins.begin()), functions.size() - 1);
        return !functions.empty() && functions[i] == 4;  // Alt0
    }

    // Leaves the PWM running with duty 0.
    bool Prepare(const PwmHardware& hw) {
        const std::string pin = "GPIO" + std::to_string(config_.pwm_gpio);
        const std::string chip = FindChip(hw.pwm_class);
        if (chip.empty()) return Fail("the Pi's PWM is not switched on" + std::string(kSetUp));
        if (!PinIsRouted(hw.device_tree)) {
            return Fail("the PWM overlay in config.txt does not lead to " + pin +
                        " (needed: dtoverlay=pwm,pin=" + std::to_string(config_.pwm_gpio) + ",func=4)");
        }
        // Before the first write: this also fails if another turretd has the output.
        if (config_.dir_gpio >= 0) {
            std::string error;
            fds_.dir = hw.hold_low(config_.dir_gpio, &error);
            if (fds_.dir < 0) return Fail("GPIO" + std::to_string(config_.dir_gpio) + " (DIR): " + error);
        }

        const int channel = config_.pwm_gpio == 12 ? 0 : 1;
        const std::string dir = chip + "/pwm" + std::to_string(channel);
        if (!fs::exists(dir)) {
            const int fd = ::open((chip + "/export").c_str(), O_WRONLY | O_CLOEXEC);
            const int err = fd < 0 ? errno : WriteNumber(write_, fd, channel);
            if (fd >= 0) ::close(fd);
            if (err) return Fail("PWM of " + pin + ": " + Reason(err));
        }
        const auto open = [&](const char* name) { return ::open((dir + "/" + name).c_str(), O_WRONLY | O_CLOEXEC); };
        fds_.duty = open("duty_cycle");
        if (fds_.duty >= 0) fds_.enable = open("enable");
        const int period = fds_.enable >= 0 ? open("period") : -1;
        if (period < 0) return Fail("PWM of " + pin + ": " + Reason(errno));

        // A killed turretd may have left it running. The kernel refuses these
        // two while there is no period yet; then it is off anyway.
        SwitchOff(write_, fds_);
        const int polarity = open("polarity");
        int err = WriteNumber(write_, period, period_ns_);
        if (!err) err = WriteNumber(write_, fds_.duty, 0);
        if (!err && polarity >= 0 && write_(polarity, "normal\n", 7, 0) != 7) err = errno;
        if (!err) err = WriteNumber(write_, fds_.enable, 1);
        ::close(period);
        if (polarity >= 0) ::close(polarity);
        return err ? Fail("PWM of " + pin + ": " + Reason(err)) : true;
    }

    bool StartHelper() {
        int s[2];
        if (::socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, s) != 0) {
            return Fail(std::string("helper process: ") + std::strerror(errno));
        }
        // The smallest buffer there is, a few messages: a helper that hangs is
        // noticed soon.
        const int small = 0;
        ::setsockopt(s[0], SOL_SOCKET, SO_SNDBUF, &small, sizeof(small));
        const int64_t max_duty_ns = DutyNs(TriggerDuty(config_, 1));

        sigset_t all, before;
        sigfillset(&all);
        ::pthread_sigmask(SIG_BLOCK, &all, &before);
        helper_ = ::fork();
        if (helper_ == 0) RunHelper(s[1], fds_, max_duty_ns, write_);
        const int err = errno;
        ::pthread_sigmask(SIG_SETMASK, &before, nullptr);
        ::close(s[1]);
        sock_ = s[0];
        last_sent_ns_ = NowNs();
        return helper_ > 0 ? true : Fail(std::string("helper process: ") + std::strerror(err));
    }

    void SwitchOffDuty() {
        value_ = duty_ = 0;
        WriteNumber(write_, fds_.duty, 0);
    }

    void Reap() {
        int status = 0;
        if (helper_ <= 0 || ::waitpid(helper_, &status, WNOHANG) == 0) return;
        helper_ = -1;
        if (WIFEXITED(status)) exit_code_ = WEXITSTATUS(status);
    }

    void Close() {
        if (fds_.duty >= 0 && fds_.enable >= 0) SwitchOff(write_, fds_);
        for (int* fd : {&fds_.duty, &fds_.enable, &fds_.dir}) {  // DIR last
            if (*fd >= 0) ::close(*fd);
            *fd = -1;
        }
    }

    const TriggerConfig config_;
    const WriteFn write_;
    const int64_t period_ns_;
    Fds fds_;
    int sock_ = -1;
    pid_t helper_ = -1;
    int exit_code_ = 0;
    int64_t last_sent_ns_ = 0;
    double value_ = 0, duty_ = 0;
    Problem problem_ = Problem::None;
    std::string error_;
};

}  // namespace

int HoldGpioLow(int gpio, std::string* error) {
    std::error_code ec;
    int result = -1;
    *error = "no GPIO driver found";
    for (const auto& e : fs::directory_iterator("/dev", ec)) {
        if (e.path().filename().string().rfind("gpiochip", 0) != 0) continue;
        const int chip = ::open(e.path().c_str(), O_RDWR | O_CLOEXEC);
        if (chip < 0) {
            *error = Reason(errno);
            continue;
        }
        gpiochip_info info{};
        // The header's pins; other chips are the LEDs, the power controller...
        if (::ioctl(chip, GPIO_GET_CHIPINFO_IOCTL, &info) == 0 &&
            std::strncmp(info.label, "pinctrl-bcm2", 12) == 0) {
            gpio_v2_line_request line{};
            line.offsets[0] = static_cast<__u32>(gpio);
            line.num_lines = 1;
            line.config.flags = GPIO_V2_LINE_FLAG_OUTPUT;  // low unless told otherwise
            std::strncpy(line.consumer, "turret DIR", sizeof(line.consumer) - 1);
            if (::ioctl(chip, GPIO_V2_GET_LINE_IOCTL, &line) == 0) {
                result = line.fd;
            } else {
                *error = errno == EBUSY ? "in use by another program (a second turretd?)" : Reason(errno);
            }
            ::close(chip);
            break;
        }
        ::close(chip);
    }
    return result;
}

std::unique_ptr<TriggerOutput> OpenPwmOutput(const TriggerConfig& config, const PwmHardware& hardware) {
    return std::make_unique<PwmOutput>(config, hardware);
}

}  // namespace turret
