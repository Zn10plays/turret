#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators_all.hpp>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <thread>
#include <vector>

#include "turret/trigger/pwm_output.h"

using namespace turret;
using namespace std::chrono_literals;
using Catch::Approx;

TEST_CASE("duty: 0 released, 40 % at the start of the press, 55 % all the way") {
    const TriggerConfig c;
    CHECK(TriggerDuty(c, 0) == 0);
    CHECK(TriggerDuty(c, -1) == 0);
    CHECK(TriggerDuty(c, std::nan("")) == 0);
    CHECK(TriggerDuty(c, 1e-9) == Approx(0.40));
    CHECK(TriggerDuty(c, 0.5) == Approx(0.475));
    CHECK(TriggerDuty(c, 1) == Approx(0.55));
    CHECK(TriggerDuty(c, 5) == Approx(0.55));
}

// ---------------------------------------------------------------------
// The hardware PWM, on a folder that behaves like the kernel's
// ---------------------------------------------------------------------

namespace {

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

std::string Slurp(const fs::path& p) {
    std::ifstream f(p);
    std::string s((std::istreambuf_iterator<char>(f)), {});
    while (!s.empty() && s.back() == '\n') s.pop_back();
    return s;
}
long Number(const fs::path& p) { return std::atol(Slurp(p).c_str()); }
void Put(const fs::path& p, const std::string& s) { std::ofstream(p) << s; }

void MakeChannel(const fs::path& dir) {
    fs::create_directories(dir);
    Put(dir / "period", "0");
    Put(dir / "duty_cycle", "0");
    Put(dir / "enable", "0");
    Put(dir / "polarity", "normal");
}

// Refuses what the kernel refuses (pwm_apply_state()), and notes the rest down.
ssize_t KernelWrite(int fd, const void* data, size_t size, off_t) {
    const fs::path file = fs::read_symlink("/proc/self/fd/" + std::to_string(fd));
    const std::string name = file.filename(), text(static_cast<const char*>(data), size);
    const long value = std::atol(text.c_str());
    if (fs::exists(file.parent_path() / "broken")) { errno = ENODEV; return -1; }
    if (name == "export") {
        const fs::path dir = file.parent_path() / ("pwm" + std::to_string(value));
        if (fs::exists(dir)) { errno = EBUSY; return -1; }
        MakeChannel(dir);
        return static_cast<ssize_t>(size);
    }
    const fs::path dir = file.parent_path();
    const long period = name == "period" ? value : Number(dir / "period");
    const long duty = name == "duty_cycle" ? value : Number(dir / "duty_cycle");
    if (period == 0 || duty > period) { errno = EINVAL; return -1; }
    if (name == "polarity" && Number(dir / "enable") == 1) { errno = EBUSY; return -1; }
    if (::ftruncate(fd, 0) != 0 || ::pwrite(fd, data, size, 0) < 0) return -1;
    std::ofstream(dir / "log", std::ios::app) << name << "=" << text;
    return static_cast<ssize_t>(size);
}

bool Within(std::chrono::milliseconds limit, const std::function<bool()>& ok) {
    const auto end = Clock::now() + limit;
    while (!ok()) {
        if (Clock::now() > end) return false;
        std::this_thread::sleep_for(1ms);
    }
    return true;
}

std::vector<pid_t> Children(pid_t pid) {
    std::ifstream f("/proc/" + std::to_string(pid) + "/task/" + std::to_string(pid) + "/children");
    return {std::istream_iterator<pid_t>(f), {}};
}
bool Alive(pid_t pid) { return ::kill(pid, 0) == 0; }

struct FakePi {
    fs::path root;
    PwmHardware hw;
    TriggerConfig config;
    int dir_watch = -1;  // end of file once nobody holds the DIR pin
    int dir_pin = -2;

    FakePi() {
        // In memory, like the real /sys: a busy SD card can stall for seconds.
        char name[] = "/dev/shm/turret-pwm-XXXXXX";
        root = ::mkdtemp(name);
        // As on a Pi 4 with another PWM chip that must be left alone.
        AddChip("pwmchip0", "fe20c800.pwm");
        AddChip("pwmchip3", "fe20c000.pwm");
        Overlay(13, 4);
        config.driver = "sysfs";
        hw.pwm_class = root / "class";
        hw.device_tree = root / "dt";
        hw.write = KernelWrite;
        hw.hold_low = [this](int pin, std::string*) {
            dir_pin = pin;
            CHECK(Slurp(pwm() / "log").empty());  // before anything is written
            int fds[2];
            REQUIRE(::pipe2(fds, O_CLOEXEC | O_NONBLOCK) == 0);
            if (dir_watch >= 0) ::close(dir_watch);
            dir_watch = fds[0];
            return fds[1];
        };
    }
    ~FakePi() {
        if (dir_watch >= 0) ::close(dir_watch);
        fs::remove_all(root);
    }
    void AddChip(const std::string& chip, const std::string& device) {
        fs::create_directories(root / "class" / chip);
        fs::create_directories(root / "devices" / device);
        fs::create_symlink(root / "devices" / device, root / "class" / chip / "device");
        Put(root / "class" / chip / "export", "");
    }
    void Overlay(char pin, char function) {
        const fs::path node = root / "dt/soc/gpio@7e200000/pwm_pins";
        fs::create_directories(node);
        Put(node / "brcm,pins", std::string{0, 0, 0, pin});
        Put(node / "brcm,function", std::string{0, 0, 0, function});
    }
    fs::path pwm() const { return root / "class/pwmchip3/pwm1"; }
    long duty() const { return Number(pwm() / "duty_cycle"); }
    bool enabled() const { return Number(pwm() / "enable") == 1; }
    bool off() const { return duty() == 0 || !enabled(); }
    bool dir_held() const { char c; return ::read(dir_watch, &c, 1) < 0 && errno == EAGAIN; }
    std::unique_ptr<TriggerOutput> Open() { return OpenPwmOutput(config, hw); }
};

// Presses the trigger every 5 ms, as the motion thread does.
void Press(TriggerOutput& out, double value, std::chrono::milliseconds t) {
    for (const auto end = Clock::now() + t; Clock::now() < end; std::this_thread::sleep_for(5ms)) out.Set(value);
}

// The same until something has happened. Patient: the Pi may be busy.
bool PressUntil(TriggerOutput& out, double value, const std::function<bool()>& ok) {
    return Within(3000ms, [&] { out.Set(value); return ok(); });
}

// A stand-in for turretd in a process of its own. Returns once it is pressing.
pid_t Turretd(FakePi& pi, const std::function<void(TriggerOutput&)>& run) {
    const pid_t pid = ::fork();
    if (pid == 0) {
        ::setpgid(0, 0);
        ::prctl(PR_SET_PDEATHSIG, SIGKILL);  // if the test gives up
        const auto out = pi.Open();
        run(*out);
        ::_exit(0);
    }
    REQUIRE(Within(3000ms, [&] { return pi.duty() > 0; }));
    return pid;
}
void PressForever(TriggerOutput& out) { while (true) Press(out, 1, 1000ms); }

}  // namespace

TEST_CASE("pwm: starts at 0, follows the trigger, ends at 0") {
    FakePi pi;
    {
        const auto out = pi.Open();
        INFO(out->status().error);
        REQUIRE(out->status().available);
        CHECK(out->status().driver == "sysfs");
        CHECK(pi.dir_pin == 12);
        CHECK(pi.enabled());
        CHECK(pi.duty() == 0);
        CHECK(Number(pi.pwm() / "period") == 66667);

        CHECK(PressUntil(*out, 1, [&] { return pi.duty() == 36667; }));  // 55 %
        CHECK(out->status().duty == Approx(0.55));
        CHECK(out->status().value == 1);
        CHECK(PressUntil(*out, 1e-6, [&] { return pi.duty() == 26667; }));  // 40 %
        CHECK(PressUntil(*out, 1e9, [&] { return pi.duty() == 36667; }));
        for (const double released : {0.0, -1.0, std::nan("")}) {
            REQUIRE(PressUntil(*out, 1, [&] { return pi.duty() > 0; }));
            CHECK(PressUntil(*out, released, [&] { return pi.duty() == 0; }));
            CHECK(out->status().value == 0);
        }
        REQUIRE(PressUntil(*out, 1, [&] { return pi.duty() > 0; }));
        CHECK(pi.dir_held());
    }
    CHECK(pi.duty() == 0);
    CHECK_FALSE(pi.enabled());
    CHECK_FALSE(pi.dir_held());
    CHECK_FALSE(fs::exists(pi.root / "class/pwmchip0/pwm1"));
    CHECK(Children(::getpid()).empty());
    fs::remove(pi.pwm() / "log");
    CHECK(pi.Open()->status().available);  // and again, now that it is exported
}

TEST_CASE("pwm: takes over whatever a killed program left behind") {
    FakePi pi;
    MakeChannel(pi.pwm());
    const auto [period, duty, enable, polarity] = GENERATE(table<const char*, const char*, const char*, const char*>({
        {"1000", "900", "1", "inversed"}, {"66667", "36667", "1", "normal"}, {"9000000", "8000000", "0", "inversed"}}));
    Put(pi.pwm() / "period", period);
    Put(pi.pwm() / "duty_cycle", duty);
    Put(pi.pwm() / "enable", enable);
    Put(pi.pwm() / "polarity", polarity);
    const auto out = pi.Open();
    INFO(out->status().error);
    REQUIRE(out->status().available);
    CHECK(Slurp(pi.pwm() / "log").rfind("duty_cycle=0\n", 0) == 0);  // first of all
    CHECK(pi.duty() == 0);
    CHECK(Number(pi.pwm() / "period") == 66667);
    CHECK(Slurp(pi.pwm() / "polarity") == "normal");
    CHECK(pi.enabled());
}

TEST_CASE("pwm: off when Set() stops coming, on again when it returns") {
    FakePi pi;
    const auto out = pi.Open();
    Press(*out, 1, 300ms);  // held much longer than the dead man's time
    CHECK(PressUntil(*out, 1, [&] { return pi.duty() > 0; }));
    const auto t = Clock::now();
    REQUIRE(Within(1000ms, [&] { return pi.duty() == 0; }));
    CHECK(Clock::now() - t > 50ms);  // by itself, not because of a passing hiccup
    CHECK(PressUntil(*out, 1, [&] { return pi.duty() > 0; }));
}

TEST_CASE("pwm: off when turretd is killed, and the helper ends") {
    FakePi pi;
    // For the DIR pin, which has to be held from here to be watched.
    std::string e;
    const int dir = pi.hw.hold_low(12, &e);
    pi.hw.hold_low = [dir](int, std::string*) { return dir; };
    const pid_t turretd = Turretd(pi, PressForever);
    ::close(dir);
    const auto helpers = Children(turretd);
    REQUIRE(helpers.size() == 1);
    CHECK(pi.dir_held());
    ::kill(turretd, SIGKILL);
    CHECK(Within(1000ms, [&] { return pi.duty() == 0 && !pi.enabled(); }));
    CHECK(Within(1000ms, [&] { return !pi.dir_held(); }));
    ::waitpid(turretd, nullptr, 0);
    CHECK(Within(1000ms, [&] { return !Alive(helpers[0]); }));
}

TEST_CASE("pwm: the helper keeps nothing else of turretd's open") {
    FakePi pi;
    int fds[2];
    REQUIRE(::pipe(fds) == 0);
    const auto out = pi.Open();
    REQUIRE(out->status().available);
    ::close(fds[1]);
    pollfd p{fds[0], POLLIN, 0};
    CHECK(::poll(&p, 1, 3000) == 1);  // end of file
    CHECK((p.revents & POLLHUP) != 0);
    ::close(fds[0]);
}

TEST_CASE("pwm: off when turretd is stopped") {
    FakePi pi;
    const pid_t turretd = Turretd(pi, PressForever);
    ::kill(turretd, SIGSTOP);
    CHECK(Within(1000ms, [&] { return pi.duty() == 0; }));
    ::kill(turretd, SIGCONT);
    CHECK(Within(1000ms, [&] { return pi.duty() > 0; }));
    ::kill(turretd, SIGKILL);
    ::waitpid(turretd, nullptr, 0);
    CHECK(Within(1000ms, [&] { return pi.off(); }));
}

TEST_CASE("pwm: a Ctrl-C for the whole group ends turretd first, then the output") {
    FakePi pi;
    const pid_t turretd = Turretd(pi, [](TriggerOutput& out) {
        for (const int s : {SIGINT, SIGTERM, SIGHUP, SIGTSTP}) ::signal(s, SIG_IGN);
        PressForever(out);
    });
    for (const int s : {SIGINT, SIGTERM, SIGHUP, SIGTSTP}) ::kill(-turretd, s);
    std::this_thread::sleep_for(200ms);
    CHECK(pi.duty() > 0);  // the helper still serves it
    ::kill(turretd, SIGKILL);
    ::waitpid(turretd, nullptr, 0);
    CHECK(Within(1000ms, [&] { return pi.off(); }));
}

TEST_CASE("pwm: a killed helper is noticed, and its output switched off") {
    FakePi pi;
    const auto out = pi.Open();
    REQUIRE(PressUntil(*out, 1, [&] { return pi.duty() > 0; }));
    REQUIRE(Children(::getpid()).size() == 1);
    ::kill(Children(::getpid())[0], SIGKILL);
    CHECK(PressUntil(*out, 1, [&] { return !out->status().available && Children(::getpid()).empty(); }));
    CHECK(pi.duty() == 0);
    const TriggerStatus s = out->status();
    CHECK_FALSE(s.available);
    CHECK(s.duty == 0);
    CHECK(s.error.find("restart") != std::string::npos);
    CHECK(pi.dir_held());
}

TEST_CASE("pwm: a hanging helper never blocks Set()") {
    FakePi pi;
    auto out = pi.Open();
    REQUIRE(PressUntil(*out, 1, [&] { return pi.duty() > 0; }));
    const pid_t helper = Children(::getpid()).at(0);
    ::kill(helper, SIGSTOP);
    auto worst = Clock::duration::zero();
    for (int i = 0; i < 80; ++i) {
        const auto t = Clock::now();
        out->Set(1);
        worst = std::max(worst, Clock::now() - t);
        std::this_thread::sleep_for(5ms);
    }
    CHECK(worst < 500ms);  // a blocking send would never return
    CHECK(pi.duty() == 0);
    CHECK_FALSE(out->status().available);

    SECTION("it comes back") {
        ::kill(helper, SIGCONT);
        CHECK(PressUntil(*out, 0, [&] { return out->status().available; }));
        std::this_thread::sleep_for(50ms);
        CHECK(PressUntil(*out, 1, [&] { return pi.duty() > 0; }));
    }
    SECTION("it does not") {
        out.reset();
        CHECK(pi.duty() == 0);
        CHECK(Children(::getpid()).empty());
    }
}

TEST_CASE("pwm: values that waited too long are not carried out") {
    FakePi pi;
    const auto out = pi.Open();
    const pid_t helper = Children(::getpid()).at(0);
    ::kill(helper, SIGSTOP);
    out->Set(1);
    std::this_thread::sleep_for(150ms);
    ::kill(helper, SIGCONT);
    std::this_thread::sleep_for(100ms);
    CHECK(Slurp(pi.pwm() / "log").find("duty_cycle=36667") == std::string::npos);
}

TEST_CASE("pwm: a PWM that fails later is reported") {
    FakePi pi;
    const auto out = pi.Open();
    REQUIRE(out->status().available);
    Put(pi.pwm() / "broken", "");
    CHECK(PressUntil(*out, 1, [&] { return out->status().error.find("No such device") != std::string::npos; }));
    CHECK_FALSE(out->status().available);
}

TEST_CASE("pwm: says what to do when it can't work") {
    FakePi pi;
    std::string expected;
    SECTION("no overlay") {
        fs::remove_all(pi.root / "class/pwmchip3");
        expected = "sudo deploy/setup-pi.sh";
    }
    SECTION("no PWM support at all") {
        fs::remove_all(pi.root / "class");
        expected = "sudo deploy/setup-pi.sh";
    }
    SECTION("overlay for the default pin") {
        pi.Overlay(18, 2);
        expected = "dtoverlay=pwm,pin=13,func=4";
    }
    SECTION("overlay without func=4") {
        pi.Overlay(13, 2);
        expected = "dtoverlay=pwm,pin=13,func=4";
    }
    SECTION("no root") {
        pi.hw.write = [](int, const void*, size_t, off_t) -> ssize_t { errno = EACCES; return -1; };
        expected = "needs root";
    }
    SECTION("DIR is taken") {
        pi.hw.hold_low = [](int, std::string* e) { *e = "in use by another program"; return -1; };
        expected = "GPIO12 (DIR): in use";
    }
    const auto out = pi.Open();
    out->Set(1);
    const TriggerStatus s = out->status();
    INFO(s.error);
    CHECK_FALSE(s.available);
    CHECK(s.duty == 0);
    CHECK(s.error.find(expected) != std::string::npos);
    CHECK(pi.off());
    CHECK(Children(::getpid()).empty());
}

TEST_CASE("the pretend outputs") {
    TriggerConfig c;
    c.driver = "sim";
    const auto sim = OpenTriggerOutput(c);
    sim->Set(1);
    CHECK(sim->status().available);
    CHECK(sim->status().duty == Approx(0.55));
    c.driver = "none";
    const auto none = OpenTriggerOutput(c);
    none->Set(1);
    CHECK_FALSE(none->status().available);
    CHECK(none->status().duty == 0);
}
