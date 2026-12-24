#include "turret/core/network_nm.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <sstream>
#include <thread>
#include <utility>

#include "turret/core/log.h"

namespace turret {
namespace {

using Clock = std::chrono::steady_clock;
constexpr int kQueryTimeoutMs = 5000;
constexpr int kSwitchTimeoutMs = 45000;
constexpr size_t kMaxOutput = 256 * 1024;

std::string FirstLine(const std::string& s) { return s.substr(0, s.find('\n')); }

// Replaced in one step, so the watcher never reads half a word.
bool WriteChoice(const std::string& path, const std::string& choice, std::string* error) {
    std::error_code ec;
    std::filesystem::create_directories(std::filesystem::path(path).parent_path(), ec);
    const std::string tmp = path + ".tmp";
    {
        std::ofstream f(tmp, std::ios::trunc);
        f << choice << "\n";
        f.close();
        if (!f) { *error = "can't write " + tmp + " (are you root?)"; return false; }
    }
    std::filesystem::rename(tmp, path, ec);
    if (ec) { *error = "can't write " + path + ": " + ec.message(); return false; }
    return true;
}

bool Report(const CommandResult& r, const std::string& what, std::string* error) {
    if (r.ok()) return true;
    *error = what + ": " + (r.error.empty() ? "nmcli failed" : FirstLine(r.error));
    return false;
}

}  // namespace

CommandResult RunCommand(const std::vector<std::string>& argv, int timeout_ms) {
    CommandResult result;
    if (argv.empty()) return result;
    int out[2], err[2];
    if (::pipe2(out, O_CLOEXEC) != 0) { result.error = std::strerror(errno); return result; }
    if (::pipe2(err, O_CLOEXEC) != 0) {
        result.error = std::strerror(errno);
        ::close(out[0]); ::close(out[1]);
        return result;
    }

    // Everything that allocates happens before fork: other threads may hold
    // the heap lock at that moment.
    std::vector<char*> args;
    for (const auto& a : argv) args.push_back(const_cast<char*>(a.c_str()));
    args.push_back(nullptr);
    std::vector<std::string> env_store;
    for (char** e = environ; *e; ++e)
        if (std::strncmp(*e, "LC_ALL=", 7) != 0 && std::strncmp(*e, "NOTIFY_SOCKET=", 14) != 0)
            env_store.emplace_back(*e);
    env_store.emplace_back("LC_ALL=C.UTF-8");  // untranslated output, intact SSIDs
    std::vector<char*> env;
    for (auto& e : env_store) env.push_back(e.data());
    env.push_back(nullptr);

    const pid_t pid = ::fork();
    if (pid == 0) {
        sigset_t none;
        sigemptyset(&none);
        ::sigprocmask(SIG_SETMASK, &none, nullptr);
        const int null_fd = ::open("/dev/null", O_RDONLY);
        ::dup2(null_fd, 0);
        ::dup2(out[1], 1);
        ::dup2(err[1], 2);
        // Libraries that open devices without O_CLOEXEC must not leak them here.
        ::close_range(3, ~0U, 0);
        ::execvpe(args[0], args.data(), env.data());
        const char* msg = std::strerror(errno);
        if (::write(2, msg, std::strlen(msg)) < 0) {}
        ::_exit(127);
    }
    ::close(out[1]);
    ::close(err[1]);
    if (pid < 0) {
        result.error = std::strerror(errno);
        ::close(out[0]); ::close(err[0]);
        return result;
    }

    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
    const auto left_ms = [&] {
        return static_cast<int>(std::max<long long>(0,
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count()));
    };
    pollfd p[2] = {{out[0], POLLIN, 0}, {err[0], POLLIN, 0}};
    std::string* sinks[2] = {&result.output, &result.error};
    while ((p[0].fd >= 0 || p[1].fd >= 0) && left_ms() > 0) {
        if (::poll(p, 2, left_ms()) < 0 && errno != EINTR) break;
        for (int i = 0; i < 2; ++i) {
            if (p[i].fd < 0 || !p[i].revents) continue;
            char buf[4096];
            const ssize_t n = ::read(p[i].fd, buf, sizeof(buf));
            if (n > 0) {
                if (sinks[i]->size() < kMaxOutput) sinks[i]->append(buf, static_cast<size_t>(n));
            } else if (n == 0 || errno != EINTR) {
                p[i].fd = -1;
            }
            p[i].revents = 0;
        }
    }
    ::close(out[0]);
    ::close(err[0]);

    int status = 0;
    pid_t reaped;
    while ((reaped = ::waitpid(pid, &status, WNOHANG)) == 0 && left_ms() > 0)
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    if (reaped == 0) {
        ::kill(pid, SIGKILL);
        while (::waitpid(pid, &status, 0) < 0 && errno == EINTR) {}
        result.error = argv[0] + " timed out";
        return result;
    }
    if (reaped > 0 && WIFEXITED(status)) result.exit_code = WEXITSTATUS(status);
    return result;
}

std::vector<std::string> SplitNmcli(const std::string& line) {
    std::vector<std::string> fields(1);
    for (size_t i = 0; i < line.size(); ++i) {
        if (line[i] == '\\' && i + 1 < line.size()) fields.back() += line[++i];
        else if (line[i] == ':') fields.emplace_back();
        else fields.back() += line[i];
    }
    return fields;
}

std::vector<NetworkStatus::Address> LocalAddresses() {
    std::vector<NetworkStatus::Address> result;
    ifaddrs* list = nullptr;
    if (::getifaddrs(&list) != 0) return result;
    for (ifaddrs* a = list; a; a = a->ifa_next) {
        if (!a->ifa_addr || a->ifa_addr->sa_family != AF_INET) continue;
        if (!(a->ifa_flags & IFF_UP) || (a->ifa_flags & IFF_LOOPBACK)) continue;
        char ip[INET_ADDRSTRLEN];
        ::inet_ntop(AF_INET, &reinterpret_cast<sockaddr_in*>(a->ifa_addr)->sin_addr, ip, sizeof(ip));
        result.push_back({a->ifa_name, ip});
    }
    ::freeifaddrs(list);
    return result;
}

NetworkStatus QueryNetwork(const NmOptions& o) {
    NetworkStatus s;
    s.addresses = LocalAddresses();
    const auto dev = RunCommand(
        {o.nmcli, "-t", "-f", "DEVICE,TYPE,STATE,CONNECTION", "device"}, kQueryTimeoutMs);
    if (!dev.ok()) return s;
    s.available = o.control;

    std::string connection;
    std::istringstream lines(dev.output);
    for (std::string line; std::getline(lines, line);) {
        const auto f = SplitNmcli(line);
        // "connected (externally)" and "connected (site only)" count as well.
        if (f.size() >= 4 && f[0] == o.wifi_interface && f[2].rfind("connected", 0) == 0)
            connection = f[3];
    }
    if (connection.empty()) return s;
    if (connection == o.hotspot_profile) {
        s.mode = "hotspot";
        const auto r = RunCommand({o.nmcli, "-t", "-f", "802-11-wireless.ssid", "connection",
                                   "show", "id", o.hotspot_profile}, kQueryTimeoutMs);
        const auto f = SplitNmcli(FirstLine(r.output));
        if (r.ok() && f.size() == 2) s.ssid = f[1];
        return s;
    }
    s.mode = "wifi";
    s.ssid = connection;  // usually the same; replaced if the radio list has it
    const auto wifi = RunCommand({o.nmcli, "-t", "-f", "ACTIVE,SIGNAL,SSID", "device", "wifi",
                                  "list", "ifname", o.wifi_interface, "--rescan", "no"},
                                 kQueryTimeoutMs);
    std::istringstream aps(wifi.output);
    for (std::string line; std::getline(aps, line);) {
        const auto f = SplitNmcli(line);
        if (f.size() == 3 && f[0] == "yes") {
            s.signal = std::clamp(std::atoi(f[1].c_str()), 0, 100);
            if (!f[2].empty()) s.ssid = f[2];
        }
    }
    return s;
}

bool SwitchToHotspot(const NmOptions& o, std::string* error) {
    if (!RunCommand({o.nmcli, "-t", "-f", "connection.id", "connection", "show", "id",
                     o.hotspot_profile}, kQueryTimeoutMs).ok()) {
        *error = "the hotspot is not set up; run deploy/install.sh";
        return false;
    }
    // The choice first, or the watcher could undo the switch.
    if (!WriteChoice(o.choice_file, "hotspot", error)) return false;
    if (Report(RunCommand({o.nmcli, "-w", "30", "connection", "up", "id", o.hotspot_profile,
                           "ifname", o.wifi_interface}, kSwitchTimeoutMs),
               "starting the hotspot failed", error)) return true;
    std::string ignored;
    WriteChoice(o.choice_file, "auto", &ignored);
    return false;
}

bool SwitchToWifi(const NmOptions& o, std::string* error) {
    if (!WriteChoice(o.choice_file, "auto", error)) return false;
    if (QueryNetwork(o).mode != "hotspot") return true;
    return Report(RunCommand({o.nmcli, "-w", "15", "connection", "down", "id",
                              o.hotspot_profile}, kSwitchTimeoutMs),
                  "stopping the hotspot failed", error);
}

struct NmNetwork::Impl {
    enum class Want { None, Hotspot, Wifi };

    explicit Impl(NmOptions o) : options(std::move(o)) {}

    NmOptions options;
    std::mutex mutex;
    std::condition_variable wake;
    NetworkStatus status;
    Want want = Want::None;
    bool stop = false;
    std::thread thread;

    void Loop() {
        std::unique_lock<std::mutex> lock(mutex);
        while (!stop) {
            const Want now = std::exchange(want, Want::None);
            lock.unlock();
            if (now != Want::None) {
                // Lets the reply reach the browser before its network goes away.
                std::this_thread::sleep_for(std::chrono::milliseconds(300));
                const bool hotspot = now == Want::Hotspot;
                std::string error;
                LOG_INFO("network") << "switching to " << (hotspot ? "the hotspot" : "Wi-Fi");
                if (!(hotspot ? SwitchToHotspot(options, &error) : SwitchToWifi(options, &error)))
                    LOG_ERROR("network") << error;
            }
            NetworkStatus fresh = QueryNetwork(options);
            lock.lock();
            if (fresh.mode != status.mode || fresh.ssid != status.ssid)
                LOG_INFO("network") << "Wi-Fi: " << fresh.mode
                                    << (fresh.ssid.empty() ? "" : " " + fresh.ssid);
            status = std::move(fresh);
            wake.wait_for(lock, std::chrono::milliseconds(options.refresh_ms),
                          [this] { return stop || want != Want::None; });
        }
    }

    bool Queue(Want w, std::string* error) {
        std::lock_guard<std::mutex> lock(mutex);
        if (!options.control) {
            *error = "network switching is off in the config (service.network_control)";
            return false;
        }
        if (!status.available) { *error = "NetworkManager is not available"; return false; }
        want = w;
        wake.notify_all();
        return true;
    }
};

NmNetwork::NmNetwork(NmOptions options) : impl_(std::make_unique<Impl>(std::move(options))) {
    impl_->thread = std::thread([this] { impl_->Loop(); });
}

NmNetwork::~NmNetwork() {
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->stop = true;
    }
    impl_->wake.notify_all();
    impl_->thread.join();
}

NetworkStatus NmNetwork::Get() {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->status;
}

bool NmNetwork::StartHotspot(std::string* error) { return impl_->Queue(Impl::Want::Hotspot, error); }
bool NmNetwork::UseWifi(std::string* error) { return impl_->Queue(Impl::Want::Wifi, error); }

}  // namespace turret
