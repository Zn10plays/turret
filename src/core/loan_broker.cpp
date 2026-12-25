#include "turret/core/loan_broker.h"

#include <fcntl.h>
#include <grp.h>
#include <poll.h>
#include <pwd.h>
#include <sys/eventfd.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <filesystem>
#include <list>
#include <mutex>
#include <sstream>
#include <thread>

#include "turret/core/log.h"

namespace turret {
namespace {

using Clock = std::chrono::steady_clock;
constexpr size_t kMaxClients = 32;
constexpr size_t kMaxRequest = 512;
constexpr int kRequestTimeoutMs = 5000;
// A borrow right after another one waits for the hardware to be reopened first.
constexpr auto kReturnWait = std::chrono::seconds(20);

bool SendLine(int fd, const std::string& text) {
    const std::string line = text + "\n";
    size_t sent = 0;
    while (sent < line.size()) {
        const ssize_t n = ::send(fd, line.data() + sent, line.size() - sent, MSG_NOSIGNAL);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return false;
        sent += static_cast<size_t>(n);
    }
    return true;
}

// Borrower names end up in logs and the web page.
std::string Printable(std::string s) {
    for (char& c : s) if (static_cast<unsigned char>(c) < 0x20 || c == 0x7f) c = ' ';
    return s.substr(0, 80);
}

std::string PeerName(int fd) {
    ucred cred{};
    socklen_t len = sizeof(cred);
    if (::getsockopt(fd, SOL_SOCKET, SO_PEERCRED, &cred, &len) != 0) return "unknown";
    passwd pw{};
    passwd* found = nullptr;
    char buf[2048];
    ::getpwuid_r(cred.uid, &pw, buf, sizeof(buf), &found);
    return (found ? std::string(found->pw_name) : "uid " + std::to_string(cred.uid)) +
           ", pid " + std::to_string(cred.pid);
}

}  // namespace

struct LoanBroker::Impl {
    struct Device {
        Loanable* hw;
        std::string name;
        std::string state = "free";
        std::string borrower;
    };
    struct Client {
        std::thread thread;
        std::atomic<bool> done{false};
    };

    Impl(Options o, std::vector<Loanable*> hw) : options(std::move(o)) {
        for (Loanable* l : hw) devices.push_back({l, l->loan_name(), "free", ""});
    }

    Options options;
    std::vector<Device> devices;  // state and borrower guarded by mutex
    std::mutex mutex;
    std::condition_variable changed;
    std::atomic<bool> stopping{false};
    int lock_fd = -1, listen_fd = -1, stop_fd = -1;
    std::thread accept_thread;
    std::list<Client> clients;    // accept thread only, then Stop()

    // Waits for input or hang-up. 1 = ready, 0 = timed out, -1 = stopping.
    int Wait(int fd, int timeout_ms, bool heed_stop = true) {
        const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
        for (;;) {
            int left = -1;
            if (timeout_ms >= 0) {
                left = static_cast<int>(std::max<long long>(0,
                    std::chrono::duration_cast<std::chrono::milliseconds>(
                        deadline - Clock::now()).count()));
            }
            pollfd p[2] = {{fd, POLLIN, 0}, {heed_stop ? stop_fd : -1, POLLIN, 0}};
            const int n = ::poll(p, 2, left);
            if (n < 0 && errno == EINTR) continue;
            if (n <= 0) return 0;
            return p[1].revents ? -1 : 1;
        }
    }

    // True once the peer has closed; anything it still sends is ignored.
    bool DrainedToEof(int fd) {
        char buf[256];
        const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
        return n == 0 || (n < 0 && errno != EINTR && errno != EAGAIN);
    }

    void SetState(const std::vector<Device*>& devs, const char* state,
                  const std::string& borrower) {
        std::lock_guard<std::mutex> lock(mutex);
        for (Device* d : devs) { d->state = state; d->borrower = borrower; }
        changed.notify_all();
    }

    void ReclaimAll(const std::vector<Device*>& devs) {
        for (Device* d : devs) {
            SetState({d}, "returning", d->borrower);
            try {
                d->hw->Reclaim();
                LOG_INFO("loan") << d->name << " is back";
            } catch (const std::exception& e) {
                LOG_ERROR("loan") << "taking back " << d->name << " failed: " << e.what();
            }
            SetState({d}, "free", "");
        }
    }

    // Marks the devices as ours, or says why not.
    bool Reserve(const std::vector<Device*>& devs, const std::string& borrower,
                 std::string* why) {
        std::unique_lock<std::mutex> lock(mutex);
        const auto returning = [&] {
            return std::any_of(devs.begin(), devs.end(),
                               [](Device* d) { return d->state == "returning"; });
        };
        changed.wait_for(lock, kReturnWait, [&] { return stopping || !returning(); });
        if (stopping) { *why = "the service is stopping"; return false; }
        for (Device* d : devs) {
            if (d->state != "free") {
                *why = d->name + " already borrowed by " + d->borrower;
                return false;
            }
        }
        for (Device* d : devs) { d->state = "releasing"; d->borrower = borrower; }
        return true;
    }

    void Borrow(int fd, const std::string& names, const std::string& what) {
        std::vector<Device*> wanted;
        std::istringstream list(names);
        for (std::string name; std::getline(list, name, ',');) {
            auto it = std::find_if(devices.begin(), devices.end(),
                                   [&](const Device& d) { return d.name == name; });
            if (it == devices.end()) {
                SendLine(fd, "error there is no device called " + Printable(name));
                return;
            }
            if (std::find(wanted.begin(), wanted.end(), &*it) == wanted.end())
                wanted.push_back(&*it);
        }
        if (wanted.empty()) { SendLine(fd, "error nothing to borrow"); return; }

        const std::string borrower =
            Printable(what.empty() ? "a program" : what) + " (" + PeerName(fd) + ")";
        std::string why;
        if (!Reserve(wanted, borrower, &why)) { SendLine(fd, "error " + why); return; }

        std::vector<Device*> released;
        for (Device* d : wanted) {
            bool ok = false;
            why.clear();
            try {
                ok = d->hw->Release(borrower, &why);
            } catch (const std::exception& e) {
                why = e.what();
            }
            if (!ok) {
                if (why.empty()) why = d->name + " can't be released now";
                break;
            }
            released.push_back(d);
        }
        if (released.size() != wanted.size()) {
            // All or nothing. Reclaim first, so that a retry finds everything free.
            LOG_WARN("loan") << names << " refused to " << borrower << ": " << why;
            const std::vector<Device*> refused(
                wanted.begin() + static_cast<long>(released.size()), wanted.end());
            SetState(refused, "free", "");
            ReclaimAll(released);
            SendLine(fd, "error " + why);
            return;
        }

        SetState(released, "on_loan", borrower);
        LOG_INFO("loan") << names << " lent to " << borrower;
        SendLine(fd, "ok");  // if the peer is gone already, the wait below ends at once
        int ready;
        while ((ready = Wait(fd, -1)) == 1 && !DrainedToEof(fd)) {}
        if (ready < 0) {
            SendLine(fd, "revoke");
            const auto deadline =
                Clock::now() + std::chrono::milliseconds(options.revoke_wait_ms);
            for (;;) {
                const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
                    deadline - Clock::now()).count();
                if (left <= 0 || Wait(fd, static_cast<int>(left), false) != 1) {
                    LOG_WARN("loan") << borrower << " did not let go in time";
                    break;
                }
                if (DrainedToEof(fd)) break;
            }
        }
        SetState(released, "returning", borrower);
        std::this_thread::sleep_for(std::chrono::milliseconds(options.reclaim_delay_ms));
        ReclaimAll(released);
    }

    void Serve(int fd) {
        std::string request;
        const auto deadline = Clock::now() + std::chrono::milliseconds(kRequestTimeoutMs);
        while (request.find('\n') == std::string::npos) {
            const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
                deadline - Clock::now()).count();
            if (left <= 0 || request.size() > kMaxRequest ||
                Wait(fd, static_cast<int>(left)) != 1) return;
            char buf[256];
            const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
            if (n <= 0) return;
            request.append(buf, static_cast<size_t>(n));
        }
        std::istringstream line(request.substr(0, request.find('\n')));
        std::string verb;
        line >> verb;
        if (verb == "list") {
            std::string reply = "ok";
            for (const Device& d : devices) reply += " " + d.name;
            SendLine(fd, reply);
        } else if (verb == "status") {
            std::string reply = "ok";
            {
                std::lock_guard<std::mutex> lock(mutex);
                for (const Device& d : devices)
                    reply += "\n" + d.name + " " + d.state +
                             (d.borrower.empty() ? "" : " " + d.borrower);
            }
            SendLine(fd, reply);
        } else if (verb == "borrow") {
            std::string names, what;
            line >> names >> std::ws;
            std::getline(line, what);
            Borrow(fd, names, what);
        } else {
            SendLine(fd, "error unknown request");
        }
    }

    void AcceptLoop() {
        while (Wait(listen_fd, -1) == 1) {
            const int fd = ::accept4(listen_fd, nullptr, nullptr, SOCK_CLOEXEC);
            for (auto it = clients.begin(); it != clients.end();) {
                if (it->done) { it->thread.join(); it = clients.erase(it); }
                else ++it;
            }
            if (fd < 0) {
                // Out of file descriptors: poll would return at once again.
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                continue;
            }
            if (clients.size() >= kMaxClients) {
                SendLine(fd, "error too many connections");
                ::close(fd);
                continue;
            }
            // A thread each, so that a Release taking seconds holds up nobody else.
            Client& c = clients.emplace_back();
            c.thread = std::thread([this, fd, &c] {
                Serve(fd);
                ::close(fd);
                c.done = true;
            });
        }
    }

    bool Open(std::string* error) {
        const auto fail = [&](const std::string& what) {
            *error = what + ": " + std::strerror(errno);
            return false;
        };
        const std::string& path = options.socket_path;
        sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        if (path.empty() || path.size() >= sizeof(addr.sun_path)) {
            *error = "loan socket path is empty or too long: '" + path + "'";
            return false;
        }
        std::memcpy(addr.sun_path, path.c_str(), path.size());
        std::error_code ec;
        const auto parent = std::filesystem::path(path).parent_path();
        if (!parent.empty()) std::filesystem::create_directories(parent, ec);
        if (ec) {
            *error = "can't create the folder " + parent.string() + ": " + ec.message() +
                     (::geteuid() != 0 ? " (the real hardware needs root: use sudo)" : "");
            return false;
        }

        // The kernel drops this lock however the process ends, so unlike the
        // socket file it can't go stale.
        lock_fd = ::open((path + ".lock").c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0600);
        if (lock_fd < 0) return fail("can't create " + path + ".lock");
        if (::flock(lock_fd, LOCK_EX | LOCK_NB) != 0) {
            *error = "another instance is already running (it holds " + path + ")";
            return false;
        }
        struct stat st{};
        if (::lstat(path.c_str(), &st) == 0) {
            if (!S_ISSOCK(st.st_mode)) {
                *error = path + " exists and is not a socket";
                return false;
            }
            ::unlink(path.c_str());  // left over from a crash
        }
        listen_fd = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
        if (listen_fd < 0) return fail("socket");
        // With the usual umask only the owner can connect until the chmod below.
        if (::bind(listen_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0)
            return fail("can't create " + path);
        if (!options.group.empty()) {
            const group* g = ::getgrnam(options.group.c_str());
            if (!g || ::chown(path.c_str(), static_cast<uid_t>(-1), g->gr_gid) != 0)
                LOG_WARN("loan") << "group " << options.group
                                 << " can't be given access; only root can borrow";
        }
        if (::chmod(path.c_str(), 0660) != 0) return fail("chmod " + path);
        if (::listen(listen_fd, 16) != 0) return fail("listen " + path);
        stop_fd = ::eventfd(0, EFD_CLOEXEC);
        if (stop_fd < 0) return fail("eventfd");
        return true;
    }

    void CloseAll() {
        if (listen_fd >= 0) ::unlink(options.socket_path.c_str());
        // The lock file stays: removing it would let two instances lock
        // different files of the same name.
        for (int* fd : {&listen_fd, &stop_fd, &lock_fd}) {
            if (*fd >= 0) ::close(*fd);
            *fd = -1;
        }
    }
};

LoanBroker::LoanBroker(Options options, std::vector<Loanable*> devices)
    : impl_(std::make_unique<Impl>(std::move(options), std::move(devices))) {}

LoanBroker::~LoanBroker() { Stop(); }

bool LoanBroker::Start(std::string* error) {
    if (impl_->accept_thread.joinable()) return true;
    impl_->stopping = false;
    if (!impl_->Open(error)) { impl_->CloseAll(); return false; }
    impl_->accept_thread = std::thread([this] { impl_->AcceptLoop(); });
    return true;
}

void LoanBroker::Stop() {
    if (!impl_->accept_thread.joinable()) return;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->stopping = true;
    }
    impl_->changed.notify_all();
    const uint64_t one = 1;
    if (::write(impl_->stop_fd, &one, sizeof(one)) < 0) LOG_ERROR("loan") << "stop signal failed";
    impl_->accept_thread.join();
    for (auto& c : impl_->clients) c.thread.join();
    impl_->clients.clear();
    impl_->CloseAll();
}

}  // namespace turret
