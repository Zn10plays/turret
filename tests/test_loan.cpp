// LoanBroker with fake hardware, on its own and end to end with turretctl.
#include <catch2/catch_test_macros.hpp>

#include <pty.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <sstream>
#include <thread>

#include "turret/core/loan_broker.h"
#include "turret/core/network_nm.h"

using namespace turret;
using namespace std::chrono_literals;
namespace fs = std::filesystem;

namespace {

struct FakeDevice : Loanable {
    explicit FakeDevice(std::string n) : name(std::move(n)) {}
    std::string loan_name() const override { return name; }
    bool Release(const std::string& borrower, std::string* why) override {
        ++release_calls;
        std::this_thread::sleep_for(std::chrono::milliseconds(release_ms.load()));
        if (!refuse.empty()) { *why = refuse; return false; }
        last_borrower = borrower;
        ++released;
        return true;
    }
    void Reclaim() override { ++reclaimed; }

    std::string name, refuse, last_borrower;
    std::atomic<int> release_ms{0}, release_calls{0}, released{0}, reclaimed{0};
};

bool Eventually(const std::function<bool()>& f, std::chrono::milliseconds limit = 5s) {
    const auto end = std::chrono::steady_clock::now() + limit;
    while (std::chrono::steady_clock::now() < end) {
        if (f()) return true;
        std::this_thread::sleep_for(5ms);
    }
    return f();
}

struct Rig {
    Rig() {
        char tmpl[] = "/tmp/turret-loan-XXXXXX";
        dir = ::mkdtemp(tmpl);
        options.socket_path = dir + "/sub/loan.sock";  // also tests making the folder
        options.reclaim_delay_ms = 10;
        broker = std::make_unique<LoanBroker>(options, std::vector<Loanable*>{&motors, &cameras});
        std::string error;
        const bool started = broker->Start(&error);
        INFO(error);
        REQUIRE(started);
    }
    ~Rig() { broker.reset(); fs::remove_all(dir); }

    int Connect() const {
        const int fd = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
        sockaddr_un a{};
        a.sun_family = AF_UNIX;
        std::strcpy(a.sun_path, options.socket_path.c_str());
        const timeval limit{5, 0};
        ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &limit, sizeof(limit));
        REQUIRE(::connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof(a)) == 0);
        return fd;
    }
    static void Send(int fd, const std::string& s) {
        REQUIRE(::send(fd, s.data(), s.size(), MSG_NOSIGNAL) == static_cast<ssize_t>(s.size()));
    }
    static std::string Line(int fd) {
        std::string s;
        for (char c; ::recv(fd, &c, 1, 0) == 1 && c != '\n';) s += c;
        return s;
    }
    std::string Ask(const std::string& request) const {
        const int fd = Connect();
        Send(fd, request + "\n");
        std::string all;
        char buf[512];
        for (ssize_t n; (n = ::recv(fd, buf, sizeof(buf), 0)) > 0;) all.append(buf, static_cast<size_t>(n));
        ::close(fd);
        return all;
    }

    std::vector<std::string> Ctl(std::vector<std::string> args) const {
        std::vector<std::string> v{TURRETCTL, "--socket", options.socket_path};
        v.insert(v.end(), args.begin(), args.end());
        return v;
    }
    CommandResult Run(std::vector<std::string> args) const { return RunCommand(Ctl(args), 15000); }
    // In its own process group, like a job in a terminal.
    pid_t Spawn(std::vector<std::string> args) const {
        const auto v = Ctl(args);
        std::vector<char*> argv;
        for (const auto& a : v) argv.push_back(const_cast<char*>(a.c_str()));
        argv.push_back(nullptr);
        const pid_t pid = ::fork();
        if (pid == 0) {
            ::setpgid(0, 0);
            ::execv(argv[0], argv.data());
            ::_exit(99);
        }
        return pid;
    }
    static int Wait(pid_t pid) {
        int status = 0;
        ::waitpid(pid, &status, 0);
        return WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
    }
    // The command writes its pid to a file, so tests can check that it died.
    pid_t PidFrom(const std::string& file) const {
        pid_t pid = 0;
        REQUIRE(Eventually([&] { return static_cast<bool>(std::ifstream(file) >> pid) && pid > 0; }));
        return pid;
    }
    static bool Gone(pid_t pid) {
        std::ifstream f("/proc/" + std::to_string(pid) + "/stat");
        std::string id, name, state;
        return !(f >> id >> name >> state) || state == "Z";
    }

    std::string dir;
    LoanBroker::Options options;
    FakeDevice motors{"motors"}, cameras{"cameras"};
    std::unique_ptr<LoanBroker> broker;
};

}  // namespace

TEST_CASE("list, status and bad requests") {
    Rig r;
    CHECK(r.Ask("list") == "ok motors cameras\n");
    CHECK(r.Ask("status") == "ok\nmotors free\ncameras free\n");
    CHECK(r.Ask("dance").rfind("error", 0) == 0);
    CHECK(r.Ask("borrow lasers x").rfind("error there is no device", 0) == 0);
    CHECK(r.Ask("borrow").rfind("error", 0) == 0);
    struct stat st{};
    REQUIRE(::stat(r.options.socket_path.c_str(), &st) == 0);
    CHECK((st.st_mode & 0777) == 0660);
}

TEST_CASE("a loan lasts as long as the connection, one borrower at a time") {
    Rig r;
    const int a = r.Connect();
    Rig::Send(a, "borrow motors my_test\n");
    REQUIRE(Rig::Line(a) == "ok");
    CHECK(r.motors.last_borrower.rfind("my_test (", 0) == 0);
    CHECK(r.Ask("status").find("motors on_loan my_test") != std::string::npos);
    CHECK(r.Ask("borrow motors other").rfind("error motors already borrowed by my_test", 0) == 0);
    CHECK(r.motors.release_calls == 1);

    const int b = r.Connect();  // the other device is independent
    Rig::Send(b, "borrow cameras x\n");
    CHECK(Rig::Line(b) == "ok");
    ::close(b);
    CHECK(r.motors.reclaimed == 0);
    ::close(a);
    CHECK(Eventually([&] { return r.motors.reclaimed == 1 && r.cameras.reclaimed == 1; }));
    CHECK(Eventually([&] { return r.Ask("status") == "ok\nmotors free\ncameras free\n"; }));
}

TEST_CASE("all or nothing") {
    Rig r;
    r.cameras.refuse = "camera busy";
    CHECK(r.Ask("borrow motors,cameras x") == "error camera busy\n");
    CHECK(r.motors.released == 1);
    CHECK(r.motors.reclaimed == 1);
    CHECK(r.cameras.reclaimed == 0);
    CHECK(r.Ask("status") == "ok\nmotors free\ncameras free\n");
}

TEST_CASE("disconnect during a slow release still reclaims once; others get answers") {
    Rig r;
    r.motors.release_ms = 600;
    const int a = r.Connect();
    Rig::Send(a, "borrow motors x\n");
    REQUIRE(Eventually([&] { return r.motors.release_calls == 1; }));
    const auto t = std::chrono::steady_clock::now();
    CHECK(r.Ask("status").find("motors releasing") != std::string::npos);
    CHECK(std::chrono::steady_clock::now() - t < 400ms);
    ::close(a);
    CHECK(Eventually([&] { return r.motors.reclaimed == 1; }));
    std::this_thread::sleep_for(50ms);
    CHECK(r.motors.released == 1);
    CHECK(r.motors.reclaimed == 1);
}

TEST_CASE("stop during a release and during a loan") {
    Rig r;
    r.motors.release_ms = 300;
    const int a = r.Connect(), b = r.Connect();
    Rig::Send(b, "borrow cameras y\n");
    REQUIRE(Rig::Line(b) == "ok");
    Rig::Send(a, "borrow motors x\n");
    REQUIRE(Eventually([&] { return r.motors.release_calls == 1; }));
    std::thread peer([b] { CHECK(Rig::Line(b) == "revoke"); ::close(b); });
    std::thread peer2([a] { Rig::Line(a); Rig::Line(a); ::close(a); });
    r.broker->Stop();
    peer.join();
    peer2.join();
    CHECK(r.motors.reclaimed == 1);
    CHECK(r.cameras.reclaimed == 1);
    CHECK_FALSE(fs::exists(r.options.socket_path));
}

TEST_CASE("a borrower that ignores revoke does not block stopping forever") {
    Rig r;
    LoanBroker::Options o = r.options;
    o.socket_path = r.dir + "/b.sock";
    o.revoke_wait_ms = 100;
    FakeDevice d("d");
    LoanBroker broker(o, {&d});
    std::string error;
    REQUIRE(broker.Start(&error));
    std::swap(r.options.socket_path, o.socket_path);
    const int fd = r.Connect();
    Rig::Send(fd, "borrow d x\n");
    REQUIRE(Rig::Line(fd) == "ok");
    broker.Stop();
    CHECK(d.reclaimed == 1);
    ::close(fd);
}

TEST_CASE("single instance; stale files are cleaned up") {
    Rig r;
    FakeDevice d("d");
    std::string error;
    {
        LoanBroker second(r.options, {&d});
        CHECK_FALSE(second.Start(&error));
        CHECK(error.find("another instance") != std::string::npos);
    }
    CHECK(r.Ask("list") == "ok motors cameras\n");  // the first one is unharmed

    LoanBroker::Options o;
    o.socket_path = r.dir + "/stale.sock";
    const int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    sockaddr_un a{};
    a.sun_family = AF_UNIX;
    std::strcpy(a.sun_path, o.socket_path.c_str());
    REQUIRE(::bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof(a)) == 0);
    ::close(fd);  // the file stays, as after a crash
    LoanBroker fresh(o, {&d});
    CHECK(fresh.Start(&error));

    o.socket_path = r.dir + "/file";
    std::ofstream(o.socket_path) << "precious";
    LoanBroker wrong(o, {&d});
    CHECK_FALSE(wrong.Start(&error));
    CHECK(fs::file_size(o.socket_path) == 8);
}

TEST_CASE("turretctl borrow: exit codes and hand-back") {
    Rig r;
    CHECK(r.Run({"borrow", "motors", "--", "true"}).exit_code == 0);
    const auto x = r.Run({"borrow", "all", "--", "sh", "-c", "echo hi; exit 7"});
    CHECK(x.exit_code == 7);
    CHECK(x.output == "hi\n");
    CHECK(r.Run({"borrow", "motors", "--", "/no/such"}).exit_code == 127);
    CHECK(r.Run({"borrow", "motors", "--", "/etc/passwd"}).exit_code == 126);
    CHECK(r.Run({"borrow", "motors", "--", "sh", "-c", "kill -9 $$"}).exit_code == 137);
    CHECK(Eventually([&] { return r.motors.reclaimed == 5; }));
    CHECK(r.motors.released == 5);
    CHECK(r.cameras.reclaimed == 1);
}

TEST_CASE("turretctl borrow: refusal, bad use, no service") {
    Rig r;
    r.motors.refuse = "motors are armed";
    const std::string marker = r.dir + "/ran";
    for (const char* what : {"motors", "all"}) {
        const auto x = r.Run({"borrow", what, "--", "touch", marker});
        CHECK(x.exit_code == 125);
        CHECK(x.error.find("motors are armed") != std::string::npos);
    }
    CHECK_FALSE(fs::exists(marker));
    CHECK(r.Run({"borrow", "motors", "touch", marker}).exit_code == 125);
    CHECK(r.Run({"--help"}).exit_code == 0);
    r.broker->Stop();
    CHECK(r.Run({"borrow", "motors", "--", "true"}).error.find("not running") != std::string::npos);
}

TEST_CASE("turretctl borrow: kill -9 of turretctl returns the hardware and kills the command") {
    Rig r;
    const std::string file = r.dir + "/pid";
    const pid_t ctl = r.Spawn({"borrow", "motors", "--", "sh", "-c",
                               "echo $$ > " + file + "; exec sleep 60"});
    const pid_t child = r.PidFrom(file);
    CHECK(r.motors.reclaimed == 0);
    ::kill(ctl, SIGKILL);
    CHECK(Rig::Wait(ctl) == 137);
    CHECK(Eventually([&] { return Rig::Gone(child) && r.motors.reclaimed == 1; }));
}

TEST_CASE("turretctl borrow: signals are forwarded and the command may finish") {
    Rig r;
    const std::string file = r.dir + "/pid";
    const pid_t ctl = r.Spawn({"borrow", "motors", "--", "sh", "-c",
        "trap 'sleep 0.3; exit 42' TERM; echo $$ > " + file + "; while :; do sleep 0.05; done"});
    r.PidFrom(file);
    ::kill(ctl, SIGTERM);
    std::this_thread::sleep_for(100ms);
    CHECK(r.motors.reclaimed == 0);  // still cleaning up, still on loan
    CHECK(Rig::Wait(ctl) == 42);
    CHECK(Eventually([&] { return r.motors.reclaimed == 1; }));
}

TEST_CASE("turretctl borrow: Ctrl-C in a terminal reaches the command once") {
    Rig r;
    const std::string file = r.dir + "/pid", hits = r.dir + "/hits";
    const auto v = r.Ctl({"borrow", "motors", "--", "sh", "-c",
        "trap 'echo x >> " + hits + "' INT; echo $$ > " + file +
        "; while [ ! -e " + hits + " ]; do sleep 0.05; done; sleep 0.3; exit 5"});
    std::vector<char*> argv;
    for (const auto& a : v) argv.push_back(const_cast<char*>(a.c_str()));
    argv.push_back(nullptr);
    int terminal = -1;
    const pid_t ctl = ::forkpty(&terminal, nullptr, nullptr, nullptr);
    if (ctl == 0) {
        ::execv(argv[0], argv.data());
        ::_exit(99);
    }
    r.PidFrom(file);
    REQUIRE(::write(terminal, "\x03", 1) == 1);
    CHECK(Rig::Wait(ctl) == 5);
    CHECK(fs::file_size(hits) == 2);  // one line
    CHECK(Eventually([&] { return r.motors.reclaimed == 1; }));
    ::close(terminal);
}

TEST_CASE("turretctl borrow: background programs are ended before hand-back") {
    Rig r;
    const std::string file = r.dir + "/pid";
    CHECK(r.Run({"borrow", "motors", "--", "sh", "-c",
                 "sleep 60 >/dev/null 2>&1 & echo $! > " + file}).exit_code == 0);
    CHECK(Rig::Gone(r.PidFrom(file)));
}

TEST_CASE("turretctl borrow: the command is stopped when the service stops") {
    Rig r;
    const std::string file = r.dir + "/pid";
    const pid_t ctl = r.Spawn({"borrow", "motors", "--", "sh", "-c",
                               "trap '' TERM; echo $$ > " + file + "; while :; do sleep 0.05; done"});
    const pid_t child = r.PidFrom(file);
    r.broker->Stop();
    CHECK(Rig::Gone(child));  // gone before Stop reclaimed and returned
    CHECK(r.motors.reclaimed == 1);
    CHECK(Rig::Wait(ctl) == 137);
}
