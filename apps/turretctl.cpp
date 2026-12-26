// turretctl: command line for the turret service. See Usage() and
// docs/development.md.
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <pwd.h>
#include <signal.h>
#include <sys/file.h>
#include <sys/prctl.h>
#include <sys/signalfd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <boost/json/src.hpp>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "turret/core/config.h"
#include "turret/core/network_nm.h"

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
using Args = std::vector<std::string>;

namespace {

// turretctl's own failures; the borrowed command's codes pass through (as with env).
constexpr int kFailed = 125;
constexpr const char* kUnit = "turret.service";
constexpr const char* kHotspotUnit = "turret-hotspot.service";
constexpr const char* kPasswordFile = "/etc/turret/hotspot-password";
constexpr auto kChildGrace = std::chrono::milliseconds(1500);  // < RestartSec in turret.service

struct Globals {
    std::string config = "/etc/turret/turret.yaml";
    std::string socket;  // empty = from the config
} g;

int Usage(std::ostream& os, int code) {
    os << R"(turretctl - control the turret service

  turretctl status                     service, motors, cameras, network
  turretctl logs [journalctl args]     service log, e.g. turretctl logs -f
  turretctl start | stop | restart     the background service (needs sudo)

  turretctl borrow motors|cameras|all -- <command> [args]
      Take the hardware from the running service, run the command, give the
      hardware back when it ends (also after Ctrl-C or a crash). Refused while
      the motors are armed. Returns the command's exit code; 125 = not lent.
      Motor programs need root:  sudo turretctl borrow motors -- ./my_test

  turretctl hotspot on | off           switch the Pi's Wi-Fi (needs sudo);
                                       "on" stays until "off" or a reboot
  turretctl hotspot status | password

  turretctl deploy [--dry-run] [--force] [--skip-tests] [--source DIR]
      Run the tests, install this checkout's build into /opt/turret, restart,
      and go back to the previous version if it isn't healthy within 20 s.
      Refused while armed or lent out unless --force. Needs sudo.
  turretctl rollback [--force]         back to the version before (needs sudo)
  turretctl check-config [FILE]        check a config file

Options (before the command):
  --config FILE   the service's config (default /etc/turret/turret.yaml)
  --socket PATH   loan socket (default: service.loan_socket of the config)
To use a development server: turretctl --config config/dev.yaml status
)";
    return code;
}

int Fail(const std::string& message, int code = kFailed) {
    std::cerr << "turretctl: " << message << "\n";
    return code;
}

int NeedRoot(const std::string& command) {
    return Fail("this needs root: sudo turretctl " + command);
}

turret::Config LoadServiceConfig() {
    if (::access(g.config.c_str(), R_OK) != 0) return {};
    try {
        return turret::LoadConfig(g.config);
    } catch (const std::exception& e) {
        std::cerr << "turretctl: " << g.config << ": " << e.what() << " (using defaults)\n";
        return {};
    }
}

std::string SocketPath() {
    if (!g.socket.empty()) return g.socket;
    const std::string s = LoadServiceConfig().service.loan_socket;
    return s.empty() ? "/run/turret/loan.sock" : s;
}

// Runs with our terminal; returns the exit code.
int RunVisible(const Args& argv) {
    std::cout.flush();
    std::vector<char*> args;
    for (const auto& a : argv) args.push_back(const_cast<char*>(a.c_str()));
    args.push_back(nullptr);
    const pid_t pid = ::fork();
    if (pid == 0) {
        ::execvp(args[0], args.data());
        std::perror(args[0]);
        ::_exit(127);
    }
    int status = 0;
    if (pid < 0) return 127;
    while (::waitpid(pid, &status, 0) < 0 && errno == EINTR) {}
    return WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
}

int Exec(const Args& argv) {
    std::cout.flush();
    std::vector<char*> args;
    for (const auto& a : argv) args.push_back(const_cast<char*>(a.c_str()));
    args.push_back(nullptr);
    ::execvp(args[0], args.data());
    return Fail(argv[0] + ": " + std::strerror(errno), 127);
}

// ---- Loan socket ----------------------------------------------------------

struct Connection {
    int fd = -1;
    std::string problem;
    ~Connection() { if (fd >= 0) ::close(fd); }
};

void Connect(const std::string& path, Connection& c) {
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    if (path.size() >= sizeof(addr.sun_path)) { c.problem = "socket path too long"; return; }
    std::memcpy(addr.sun_path, path.c_str(), path.size());
    // CLOEXEC: a child holding this open would keep the loan going.
    c.fd = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (c.fd >= 0 && ::connect(c.fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0) return;
    if (errno == ENOENT || errno == ECONNREFUSED)
        c.problem = "the turret service is not running (" + path + ")";
    else if (errno == EACCES || errno == EPERM)
        c.problem = "no access to " + path + "; use sudo";
    else
        c.problem = path + ": " + std::strerror(errno);
    if (c.fd >= 0) ::close(c.fd);
    c.fd = -1;
}

bool SendRequest(int fd, const std::string& line) {
    const std::string s = line + "\n";
    return ::send(fd, s.data(), s.size(), MSG_NOSIGNAL) == static_cast<ssize_t>(s.size());
}

// One line, or up to the end of the connection.
std::string ReadReply(int fd, bool whole) {
    std::string s;
    char ch;
    while (true) {
        const ssize_t n = ::recv(fd, &ch, 1, 0);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0 || (!whole && ch == '\n')) return s;
        s += ch;
    }
}

struct Loan { std::string device, state, borrower; };

std::optional<std::vector<Loan>> QueryLoans(std::string* problem) {
    Connection c;
    Connect(SocketPath(), c);
    if (c.fd < 0) { *problem = c.problem; return std::nullopt; }
    const timeval limit{3, 0};
    ::setsockopt(c.fd, SOL_SOCKET, SO_RCVTIMEO, &limit, sizeof(limit));
    SendRequest(c.fd, "status");
    std::istringstream reply(ReadReply(c.fd, true));
    std::string line;
    if (!std::getline(reply, line) || line != "ok") { *problem = "no answer"; return std::nullopt; }
    std::vector<Loan> loans;
    while (std::getline(reply, line)) {
        std::istringstream fields(line);
        Loan l;
        fields >> l.device >> l.state >> std::ws;
        std::getline(fields, l.borrower);
        loans.push_back(l);
    }
    return loans;
}

// ---- borrow ---------------------------------------------------------------

std::vector<pid_t> Children() {
    std::ifstream f("/proc/self/task/" + std::to_string(::getpid()) + "/children");
    std::vector<pid_t> pids;
    for (pid_t p; f >> p;) pids.push_back(p);
    return pids;
}

// Programs the command left in the background could still be using the
// hardware. As the subreaper we inherit them, so end them before handing back.
void EndLeftovers(std::chrono::milliseconds grace) {
    const auto start = Clock::now();
    bool told = false;
    while (true) {
        while (::waitpid(-1, nullptr, WNOHANG) > 0) {}
        const auto pids = Children();
        if (pids.empty()) return;
        const bool force = Clock::now() - start >= grace;
        if (!told && grace.count() > 0)
            std::cerr << "turretctl: stopping programs the command left running\n";
        if (!told || force)
            for (pid_t p : pids) ::kill(p, force ? SIGKILL : SIGTERM);
        told = true;
        if (Clock::now() - start > grace + std::chrono::seconds(2)) {
            std::cerr << "turretctl: some programs could not be stopped\n";
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

int Borrow(const Args& args) {
    const auto sep = std::find(args.begin(), args.end(), "--");
    if (args.empty() || sep != args.begin() + 1 || sep + 1 == args.end())
        return Fail("usage: turretctl borrow motors|cameras|all -- <command> [args]");
    std::string what = args[0];
    const Args command(sep + 1, args.end());
    if (what == "all") what = "motors,cameras";
    if (what.find_first_of(" \t\n") != std::string::npos) return Fail("bad device name");
    if (::geteuid() != 0 && fs::path(command[0]).filename() == "sudo") {
        // We could not stop a root program when the service needs the hardware back.
        return Fail("put sudo first: sudo turretctl borrow " + args[0] + " -- <command>");
    }

    Connection c;
    Connect(SocketPath(), c);
    if (c.fd < 0)
        return Fail(c.problem + "\nIf it is stopped it holds no hardware: run the command directly.");
    std::string name = fs::path(command[0]).filename();
    std::replace_if(name.begin(), name.end(), [](char ch) { return ch == '\n'; }, ' ');
    if (!SendRequest(c.fd, "borrow " + what + " " + name.substr(0, 80)))
        return Fail("lost the service");
    const std::string reply = ReadReply(c.fd, false);  // Ctrl-C here just cancels
    if (reply != "ok") {
        return Fail(args[0] + " not lent: " +
                    (reply.rfind("error ", 0) == 0 ? reply.substr(6) : "no answer from the service"));
    }

    // From here on we must outlive the command, so signals become events.
    sigset_t mask, old;
    sigemptyset(&mask);
    for (int s : {SIGINT, SIGTERM, SIGHUP, SIGQUIT, SIGCHLD}) sigaddset(&mask, s);
    ::sigprocmask(SIG_BLOCK, &mask, &old);
    const int sfd = ::signalfd(-1, &mask, SFD_CLOEXEC | SFD_NONBLOCK);
    ::prctl(PR_SET_CHILD_SUBREAPER, 1);

    const pid_t self = ::getpid();
    const pid_t child = ::fork();
    if (child < 0) return Fail(std::string("fork: ") + std::strerror(errno));
    if (child == 0) {
        // If turretctl is killed the service takes the hardware back at once,
        // so the command must not survive it.
        ::prctl(PR_SET_PDEATHSIG, SIGKILL);
        if (::getppid() != self) ::_exit(kFailed);
        ::sigprocmask(SIG_SETMASK, &old, nullptr);
        std::vector<char*> argv;
        for (const auto& a : command) argv.push_back(const_cast<char*>(a.c_str()));
        argv.push_back(nullptr);
        ::execvp(argv[0], argv.data());
        const int e = errno;
        std::fprintf(stderr, "turretctl: %s: %s\n", argv[0], std::strerror(e));
        ::_exit(e == ENOENT ? 127 : 126);
    }

    int code = -1;
    bool revoked = false, killed = false;
    Clock::time_point revoked_at;
    while (code < 0) {
        pollfd p[2] = {{sfd, POLLIN, 0}, {revoked ? -1 : c.fd, POLLIN, 0}};
        ::poll(p, 2, revoked ? 50 : -1);
        signalfd_siginfo si;
        while (::read(sfd, &si, sizeof(si)) == sizeof(si)) {
            if (si.ssi_signo == SIGCHLD) {
                int status = 0;
                if (::waitpid(child, &status, WNOHANG) == child)
                    code = WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
            } else if (si.ssi_code != SI_KERNEL) {
                // Ctrl-C comes from the kernel and reached the command too;
                // a plain `kill` only reached us.
                if (code < 0) ::kill(child, static_cast<int>(si.ssi_signo));
            }
        }
        if (p[1].revents && code < 0) {
            // "revoke", or the service died: either way it will reopen the hardware.
            std::cerr << "turretctl: the service needs " << args[0]
                      << " back; stopping the command\n";
            revoked = true;
            revoked_at = Clock::now();
            ::kill(child, SIGTERM);
        }
        if (revoked && !killed && Clock::now() - revoked_at >= kChildGrace) {
            ::kill(child, SIGKILL);
            killed = true;
        }
    }
    EndLeftovers(revoked ? std::chrono::milliseconds(0) : std::chrono::milliseconds(kChildGrace));
    return code;
}

// ---- HTTP state -----------------------------------------------------------

// GET over HTTP/1.0, so the answer is never chunked. Empty on any problem.
std::string HttpGet(const std::string& host, int port, const std::string& path) {
    addrinfo hints{}, *list = nullptr;
    hints.ai_socktype = SOCK_STREAM;
    hints.ai_flags = AI_NUMERICHOST;
    if (::getaddrinfo(host.c_str(), std::to_string(port).c_str(), &hints, &list) != 0) return "";
    const int fd = ::socket(list->ai_family, SOCK_STREAM | SOCK_CLOEXEC, 0);
    const timeval limit{2, 0};
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &limit, sizeof(limit));
    ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &limit, sizeof(limit));
    const bool connected = ::connect(fd, list->ai_addr, list->ai_addrlen) == 0;
    ::freeaddrinfo(list);
    std::string reply;
    if (connected) {
        const std::string request = "GET " + path + " HTTP/1.0\r\nHost: localhost:" +
                                    std::to_string(port) + "\r\nConnection: close\r\n\r\n";
        ::send(fd, request.data(), request.size(), MSG_NOSIGNAL);
        char buf[4096];
        const auto deadline = Clock::now() + std::chrono::seconds(4);
        for (ssize_t n; Clock::now() < deadline && reply.size() < 1 << 20 &&
                        (n = ::recv(fd, buf, sizeof(buf), 0)) > 0;)
            reply.append(buf, static_cast<size_t>(n));
    }
    ::close(fd);
    const size_t body = reply.find("\r\n\r\n");
    if (body == std::string::npos || reply.size() < 12 || reply.compare(9, 3, "200") != 0) return "";
    return reply.substr(body + 4);
}

std::optional<boost::json::object> FetchState(const turret::WebConfig& web) {
    const std::string host = web.bind == "0.0.0.0" || web.bind == "::" ? "127.0.0.1" : web.bind;
    boost::system::error_code ec;
    const auto v = boost::json::parse(HttpGet(host, web.port, "/api/state"), ec);
    if (ec || !v.is_object()) return std::nullopt;
    return v.as_object();
}

// Text at a.b.c, or "" if it isn't there.
std::string Text(const boost::json::object& o, const std::string& pointer) {
    boost::system::error_code ec;
    const boost::json::value root(o);
    const auto* v = root.find_pointer(pointer, ec);
    if (!v || ec) return "";
    return v->is_string() ? std::string(v->as_string()) : boost::json::serialize(*v);
}

// ---- service --------------------------------------------------------------

std::string ActiveState() {
    const auto r = turret::RunCommand({"systemctl", "is-active", kUnit}, 5000);
    const std::string s = r.output.substr(0, r.output.find('\n'));
    return s.empty() ? "unknown" : s;
}

int Status() {
    const turret::Config config = LoadServiceConfig();
    std::cout << "service   " << ActiveState();
    std::ifstream version("/opt/turret/current/VERSION");
    std::string v;
    if (std::getline(version, v)) std::cout << ", version " << v;
    std::cout << "\n";
    if (const auto s = FetchState(config.web)) {
        std::cout << "gimbal    " << Text(*s, "/motion/state");
        const std::string fault = Text(*s, "/motion/fault");
        if (!fault.empty()) std::cout << " (" << fault << ")";
        std::cout << ", driven by " << Text(*s, "/motion/source") << "\n"
                  << "cameras   " << Text(*s, "/vision/mode") << "\n";
    } else {
        std::cout << "web page  not answering on port " << config.web.port << "\n";
    }
    std::string problem;
    if (const auto loans = QueryLoans(&problem)) {
        for (const auto& l : *loans)
            std::cout << "loan      " << l.device << ": " << l.state
                      << (l.borrower.empty() ? "" : " - " + l.borrower) << "\n";
    } else {
        std::cout << "loans     " << problem << "\n";
    }
    const auto net = turret::QueryNetwork({});
    std::cout << "Wi-Fi     " << net.mode << (net.ssid.empty() ? "" : " " + net.ssid) << "\n";
    for (const auto& a : net.addresses)
        std::cout << "address   http://" << a.ip << ":" << config.web.port << "  (" << a.interface << ")\n";
    return 0;
}

int Service(const std::string& action) {
    if (::geteuid() != 0) return NeedRoot(action);
    return Exec({"systemctl", action, kUnit});
}

int Hotspot(const Args& args) {
    const std::string action = args.empty() ? "" : args[0];
    if (action == "password") {
        std::ifstream f(kPasswordFile);
        std::string password;
        if (!std::getline(f, password)) {
            if (::geteuid() != 0) return NeedRoot("hotspot password");
            return Fail(std::string("no ") + kPasswordFile + "; run deploy/install.sh");
        }
        std::cout << password << "\n";
        return 0;
    }
    if (action == "status") {
        const auto net = turret::QueryNetwork({});
        std::cout << net.mode << (net.ssid.empty() ? "" : " " + net.ssid) << "\n";
        return 0;
    }
    if (action != "on" && action != "off")
        return Fail("usage: turretctl hotspot on|off|status|password");
    if (::geteuid() != 0) return NeedRoot("hotspot " + action);
    // A login over Wi-Fi ends here; the switch must still complete.
    ::signal(SIGHUP, SIG_IGN);
    ::signal(SIGPIPE, SIG_IGN);
    std::string error;
    if (action == "on") {
        std::cout << "Leaving Wi-Fi for the hotspot. Then: http://10.42.0.1:"
                  << LoadServiceConfig().web.port << std::endl;
        if (!turret::SwitchToHotspot({}, &error)) return Fail(error, 1);
        std::cout << "Hotspot is on until `turretctl hotspot off` or a reboot.\n";
    } else {
        std::cout << "Leaving the hotspot for known Wi-Fi. If none is found, it returns after "
                     "about 45 s." << std::endl;
        if (!turret::SwitchToWifi({}, &error)) return Fail(error, 1);
    }
    return 0;
}

int CheckConfig(const std::string& path) {
    try {
        turret::LoadConfig(path);
    } catch (const std::exception& e) {
        return Fail(path + ": " + e.what(), 1);
    }
    std::cout << path << " is valid\n";
    return 0;
}

// ---- deploy and rollback --------------------------------------------------
//
// <root>/opt/turret/releases/<id>/{bin,web,VERSION}
//                   current, previous -> releases/<id>
//                   bin, web          -> current/bin, current/web
// so switching versions is one atomic rename of the "current" link.

struct DeployOptions {
    std::string root;            // for tests: use <root>/opt/turret and <root>/etc
    std::string source;
    bool dry_run = false, force = false, skip_tests = false, files_only = false;
};

struct Install {
    fs::path base;
    explicit Install(const std::string& root) : base(fs::path(root + "/opt/turret")) {}

    std::string Target(const char* link) const {
        std::error_code ec;
        return fs::read_symlink(base / link, ec).string();
    }
    void Link(const char* name, const std::string& target) const {
        const fs::path tmp = base / (std::string(".") + name + ".new");
        fs::remove(tmp);
        fs::create_symlink(target, tmp);
        fs::rename(tmp, base / name);
    }
    void Prune() const {
        for (const auto& e : fs::directory_iterator(base / "releases")) {
            const std::string t = "releases/" + e.path().filename().string();
            if (t != Target("current") && t != Target("previous")) fs::remove_all(e.path());
        }
    }
};

fs::path FindSource(const std::string& given) {
    for (fs::path p = fs::absolute(given.empty() ? "." : given);; p = p.parent_path()) {
        if (fs::exists(p / "deploy/turret-hotspot-watch") && fs::exists(p / "CMakeLists.txt")) return p;
        if (!given.empty() || p == p.parent_path()) return {};
    }
}

// Why the running service must not be restarted now, or "".
std::string Busy(const turret::Config& config) {
    if (ActiveState() != "active") return "";
    std::string problem;
    if (const auto loans = QueryLoans(&problem))
        for (const auto& l : *loans)
            if (l.state != "free") return l.device + " is in use by " + l.borrower;
    if (!config.web.enabled) return "";
    const auto state = FetchState(config.web);
    if (!state) return "the running service does not answer, so it may be armed";
    if (Text(*state, "/motion/state") == "armed") return "the motors are armed";
    return "";
}

// Up, answering, and the same process for 3 s.
bool WaitHealthy(const turret::Config& config) {
    const char* shorter = std::getenv("TURRET_HEALTHY_WITHIN_S");  // for tests
    const std::chrono::seconds limit(shorter ? std::atoi(shorter) : 20);
    const auto start = Clock::now();
    std::string pid;
    Clock::time_point since;
    while (Clock::now() - start < limit) {
        const auto r = turret::RunCommand(
            {"systemctl", "show", "--value", "-p", "MainPID", kUnit}, 5000);
        const bool ok = ActiveState() == "active" &&
                        (!config.web.enabled || FetchState(config.web).has_value());
        if (!ok || r.output != pid) { pid = ok ? r.output : ""; since = Clock::now(); }
        else if (Clock::now() - since >= std::chrono::seconds(3)) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
    }
    return false;
}

bool RestartAndWait(const turret::Config& config) {
    // --no-block: a version that never becomes ready must not hang us.
    turret::RunCommand({"systemctl", "reset-failed", kUnit}, 5000);
    if (RunVisible({"systemctl", "restart", "--no-block", kUnit}) != 0) return false;
    turret::RunCommand({"systemctl", "try-restart", "--no-block", kHotspotUnit}, 5000);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    return WaitHealthy(config);
}

// The build folder belongs to the developer, so don't leave root's files in it.
Args AsInvokingUser(Args argv) {
    const char* user = std::getenv("SUDO_USER");
    if (::geteuid() == 0 && user && std::string(user) != "root") {
        const Args prefix{"runuser", "-u", user, "--"};
        argv.insert(argv.begin(), prefix.begin(), prefix.end());
    }
    return argv;
}

bool SourcesNewerThan(const fs::path& source, const fs::path& binary) {
    const auto built = fs::last_write_time(binary);
    for (const char* dir : {"src", "include", "apps"}) {
        if (!fs::exists(source / dir)) continue;
        for (const auto& e : fs::recursive_directory_iterator(source / dir))
            if (e.is_regular_file() && e.last_write_time() > built) return true;
    }
    return false;
}

int LockInstall(const Install& install) {
    const int fd = ::open((install.base / ".lock").c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0600);
    if (fd >= 0 && ::flock(fd, LOCK_EX | LOCK_NB) != 0) { ::close(fd); return -1; }
    return fd;  // released when we exit
}

int Deploy(const DeployOptions& o) {
    const fs::path source = FindSource(o.source);
    if (source.empty()) return Fail("run this inside the turret checkout, or give --source DIR");
    const bool touch_service = !o.files_only;
    if (::geteuid() != 0 && o.root.empty() && !o.dry_run) return NeedRoot("deploy");
    ::signal(SIGHUP, SIG_IGN);  // a dropped login must not leave it half done
    ::signal(SIGPIPE, SIG_IGN);

    const fs::path built = source / "build/apps";
    const std::vector<fs::path> required = {built / "turretd", built / "turretctl",
                                            source / "web/index.html"};
    for (const auto& f : required)
        if (!fs::exists(f)) return Fail(f.string() + " is missing; run scripts/dev_build.sh first", 1);
    if (SourcesNewerThan(source, built / "turretd"))
        std::cerr << "warning: some source files are newer than the build; did you rebuild?\n";

    const turret::Config config = LoadServiceConfig();
    const auto refuse = [&](const std::string& why) {
        return Fail("not deploying: " + why + " (--force to do it anyway)", 1);
    };
    std::string busy;
    if (touch_service && !o.force && !(busy = Busy(config)).empty()) {
        if (!o.dry_run) return refuse(busy);
        std::cout << "would refuse now: " << busy << "\n";
    }

    const Args tests = AsInvokingUser({"ctest", "--test-dir", (source / "build").string(),
                                       "--output-on-failure", "-j2"});
    const std::string installed_config = o.root + g.config;
    const bool have_config = fs::exists(installed_config);

    std::time_t now = std::time(nullptr);
    std::tm local{};
    ::localtime_r(&now, &local);
    char stamp[32];
    std::strftime(stamp, sizeof(stamp), "%Y%m%d-%H%M%S", &local);
    const Args git{"git", "-c", "safe.directory=*", "-C", source.string()};
    Args rev = git;
    rev.insert(rev.end(), {"rev-parse", "--short", "HEAD"});
    std::string commit = turret::RunCommand(rev, 5000).output;
    commit = commit.substr(0, commit.find('\n'));
    Args dirty = git;
    dirty.insert(dirty.end(), {"status", "--porcelain", "-uno"});
    if (!turret::RunCommand(dirty, 10000).output.empty()) commit += "-modified";
    const std::string id = std::string(stamp) + (commit.empty() ? "" : "-" + commit);
    const Install install(o.root);

    if (o.dry_run) {
        std::cout << "from      " << source.string() << "\n";
        if (!o.skip_tests) std::cout << "test      ctest in " << (source / "build").string() << "\n";
        if (have_config) std::cout << "check     " << installed_config << " with the new version\n";
        std::cout << "install   " << (install.base / "releases" / id).string() << "\n"
                  << "switch    " << (install.base / "current").string() << " (was "
                  << (install.Target("current").empty() ? "nothing" : install.Target("current"))
                  << ")\n";
        if (touch_service)
            std::cout << "restart   " << kUnit << ", wait up to 20 s, roll back if unhealthy\n";
        std::cout << "Nothing was changed.\n";
        return 0;
    }

    if (!o.skip_tests) {
        std::cout << "==> Running the tests\n";
        if (RunVisible(tests) != 0) return Fail("tests failed; nothing was installed", 1);
    }
    if (have_config && RunVisible({(built / "turretctl").string(), "check-config",
                                   installed_config}) != 0)
        return Fail("the new version can't read the config; nothing was installed", 1);

    fs::create_directories(install.base / "releases");
    const int lock = LockInstall(install);
    if (lock < 0) return Fail("another deploy is running", 1);

    uintmax_t bytes = 0;
    std::vector<std::pair<fs::path, fs::path>> binaries = {
        {built / "turretd", "turretd"}, {built / "turretctl", "turretctl"},
        {source / "deploy/turret-hotspot-watch", "turret-hotspot-watch"}};
    if (fs::exists(built / "camera_probe")) binaries.push_back({built / "camera_probe", "camera_probe"});
    for (const auto& b : binaries) bytes += fs::file_size(b.first);
    for (const auto& e : fs::recursive_directory_iterator(source / "web"))
        if (e.is_regular_file()) bytes += e.file_size();
    const uintmax_t reserve = 100u << 20;  // logs and presets need room too
    const uintmax_t available = fs::space(install.base).available;
    if (available < bytes + reserve)
        return Fail("not enough disk space: " + std::to_string(available >> 20) + " MB free, " +
                    std::to_string((bytes + reserve) >> 20) + " MB needed", 1);

    std::cout << "==> Installing " << id << "\n";
    const fs::path release = install.base / "releases" / id;
    const fs::path partial = install.base / "releases" / ("." + id);
    try {
        fs::create_directories(partial / "bin");
        for (const auto& b : binaries) {
            fs::copy_file(b.first, partial / "bin" / b.second);
            fs::permissions(partial / "bin" / b.second, fs::perms(0755));
        }
        fs::copy(source / "web", partial / "web", fs::copy_options::recursive);
        std::ofstream(partial / "VERSION") << id << "\n";
        fs::rename(partial, release);
    } catch (const std::exception& e) {
        std::error_code ec;
        fs::remove_all(partial, ec);
        return Fail(std::string("copying failed, nothing changed: ") + e.what(), 1);
    }
    // The files must be on the card before the link points to them.
    for (const auto& e : fs::recursive_directory_iterator(release)) {
        const int fd = ::open(e.path().c_str(), O_RDONLY | O_CLOEXEC);
        if (fd >= 0) { ::fsync(fd); ::close(fd); }
    }

    if (touch_service && !o.force && !(busy = Busy(config)).empty()) {
        fs::remove_all(release);
        return refuse(busy);
    }

    const std::string old_current = install.Target("current");
    const std::string old_previous = install.Target("previous");
    if (!old_current.empty()) install.Link("previous", old_current);
    install.Link("current", "releases/" + id);
    install.Link("bin", "current/bin");
    install.Link("web", "current/web");

    if (touch_service) {
        std::cout << "==> Restarting (motors stay off until armed)\n";
        if (!RestartAndWait(config)) {
            RunVisible({"journalctl", "-u", kUnit, "-n", "20", "--no-pager"});
            if (old_current.empty())
                return Fail("the service is not healthy, and there is no earlier version to go "
                            "back to. See: turretctl logs", 1);
            std::cerr << "turretctl: not healthy within 20 s; going back to " << old_current << "\n";
            install.Link("current", old_current);
            if (old_previous.empty()) fs::remove(install.base / "previous");
            else install.Link("previous", old_previous);
            install.Prune();
            return Fail(RestartAndWait(config) ? "rolled back; the old version is running"
                                               : "rolled back, but the old version is not healthy "
                                                 "either. See: turretctl logs", 1);
        }
        std::cout << "Healthy.\n";
        for (const char* unit : {kUnit, kHotspotUnit}) {
            std::ifstream a(source / "deploy" / unit), b(o.root + "/etc/systemd/system/" + unit);
            std::stringstream sa, sb;
            sa << a.rdbuf();
            sb << b.rdbuf();
            if (sa.str() != sb.str())
                std::cerr << "note: deploy/" << unit
                          << " differs from the installed one; run sudo deploy/install.sh\n";
        }
    }
    install.Prune();
    std::cout << "Installed " << id << (old_current.empty() ? "" : "; `turretctl rollback` undoes it")
              << "\n";
    return 0;
}

int Rollback(const DeployOptions& o) {
    if (::geteuid() != 0 && o.root.empty()) return NeedRoot("rollback");
    const Install install(o.root);
    const std::string current = install.Target("current"), previous = install.Target("previous");
    if (previous.empty() || !fs::exists(install.base / previous))
        return Fail("there is no previous version", 1);
    const int lock = LockInstall(install);
    if (lock < 0) return Fail("a deploy is running", 1);
    const turret::Config config = LoadServiceConfig();
    if (!o.files_only && !o.force) {
        const std::string busy = Busy(config);
        if (!busy.empty()) return Fail("not rolling back: " + busy + " (--force to do it anyway)", 1);
    }
    ::signal(SIGHUP, SIG_IGN);
    ::signal(SIGPIPE, SIG_IGN);
    install.Link("current", previous);
    install.Link("previous", current);
    std::cout << "Now using " << previous << "\n";
    if (!o.files_only && !RestartAndWait(config))
        return Fail("it is not healthy. See: turretctl logs", 1);
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    Args args(argv + 1, argv + argc);
    const auto take_value = [&](std::string& into) {
        if (args.size() < 2) return false;
        into = args[1];
        args.erase(args.begin(), args.begin() + 2);
        return true;
    };
    while (!args.empty() && args[0].rfind("--", 0) == 0) {
        if (args[0] == "--config") { if (!take_value(g.config)) return Usage(std::cerr, kFailed); }
        else if (args[0] == "--socket") { if (!take_value(g.socket)) return Usage(std::cerr, kFailed); }
        else if (args[0] == "--help") return Usage(std::cout, 0);
        else return Usage(std::cerr, kFailed);
    }
    if (args.empty()) return Usage(std::cerr, kFailed);
    const std::string command = args[0];
    args.erase(args.begin());
    if (command == "help" || command == "-h") return Usage(std::cout, 0);
    if (!args.empty() && (args[0] == "--help" || args[0] == "-h")) return Usage(std::cout, 0);

    try {
        if (command == "borrow") return Borrow(args);
        if (command == "status") return Status();
        if (command == "start" || command == "stop" || command == "restart") return Service(command);
        if (command == "hotspot") return Hotspot(args);
        if (command == "check-config") return CheckConfig(args.empty() ? g.config : args[0]);
        if (command == "logs") {
            Args cmd{"journalctl", "-u", kUnit};
            if (args.empty()) args = {"-n", "100", "--no-pager"};
            cmd.insert(cmd.end(), args.begin(), args.end());
            return Exec(cmd);
        }
        if (command == "deploy" || command == "rollback") {
            DeployOptions o;
            while (!args.empty()) {
                const std::string a = args[0];
                if (a == "--source" || a == "--root") {
                    if (!take_value(a == "--source" ? o.source : o.root)) return Fail(a + " needs a value");
                    continue;
                }
                if (a == "--dry-run" && command == "deploy") o.dry_run = true;
                else if (a == "--force") o.force = true;
                else if (a == "--skip-tests") o.skip_tests = true;
                else if (a == "--files-only") o.files_only = true;  // for install.sh
                else return Fail("unknown option " + a);
                args.erase(args.begin());
            }
            return command == "deploy" ? Deploy(o) : Rollback(o);
        }
    } catch (const std::exception& e) {
        return Fail(e.what());
    }
    std::cerr << "turretctl: unknown command '" << command << "'\n\n";
    return Usage(std::cerr, kFailed);
}
