// Pi3Hat is used directly instead of through Pi3HatMoteusTransport: that one
// constructs it on a thread of its own, where a missing hat or a held lock
// terminates the process instead of throwing.

#include "turret/motion/moteus_bus.h"

#include <dirent.h>
#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <set>
#include <stdexcept>
#include <string>

#include "pi3hat.h"
#include "turret/motion/moteus_frames.h"

namespace pi3hat = mjbots::pi3hat;

namespace turret {
namespace {

constexpr char kHatLockFile[] = "/tmp/.pi3hat-lock";  // hard-coded in pi3hat.cc

// Pi3Hat's constructor sets up the SPI pins before it looks at the lock, which
// would disturb whoever is using the hat (e.g. a borrower). So look first.
void ThrowIfHatInUse() {
    const int fd = ::open(kHatLockFile, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return;  // no file, no lock; anything else Pi3Hat will report
    struct flock lock = {};
    lock.l_type = F_WRLCK;
    lock.l_whence = SEEK_SET;
    const bool held = ::fcntl(fd, F_GETLK, &lock) == 0 && lock.l_type != F_UNLCK;
    ::close(fd);
    if (held) {
        throw std::runtime_error("pi3hat is in use by another process (pid " +
                                 std::to_string(lock.l_pid) + ")");
    }
}

std::set<int> HatLockFds() {
    std::set<int> fds;
    DIR* dir = ::opendir("/proc/self/fd");
    if (!dir) return fds;
    while (const dirent* e = ::readdir(dir)) {
        char target[64] = {};
        const ssize_t n = ::readlinkat(::dirfd(dir), e->d_name, target, sizeof(target) - 1);
        if (n > 0 && std::strcmp(target, kHatLockFile) == 0) fds.insert(std::atoi(e->d_name));
    }
    ::closedir(dir);
    return fds;
}

std::unique_ptr<pi3hat::Pi3Hat> OpenHat() {
    ThrowIfHatInUse();
    const std::set<int> before = HatLockFds();
    try {
        return std::make_unique<pi3hat::Pi3Hat>(pi3hat::Pi3Hat::Configuration());
    } catch (...) {
        // A failed constructor leaks its lock file descriptor, and with it the
        // lock. We retry for as long as the service runs, so clean up.
        for (int fd : HatLockFds()) if (!before.count(fd)) ::close(fd);
        throw;
    }
}

}  // namespace

struct MoteusBus::Impl {
    std::unique_ptr<pi3hat::Pi3Hat> hat;
    std::vector<pi3hat::CanFrame> tx, rx;

    size_t Cycle(uint32_t force_can_check) {
        // Room for stale replies too, even when nothing is sent.
        rx.resize(std::max<size_t>(5, tx.size() * 2));
        pi3hat::Pi3Hat::Input input;
        input.tx_can = {tx.data(), tx.size()};
        input.rx_can = {rx.data(), rx.size()};
        input.force_can_check = force_can_check;
        try {
            return hat->Cycle(input).rx_can_size;
        } catch (const std::exception& e) {
            throw std::runtime_error(std::string("pi3hat: ") + e.what());
        }
    }
};

MoteusBus::MoteusBus() : impl_(std::make_unique<Impl>()) {
    try {
        impl_->hat = OpenHat();
    } catch (const std::exception& e) {
        throw std::runtime_error(std::string("cannot open pi3hat: ") + e.what());
    }
    impl_->Cycle((1 << 1) | (1 << 2) | (1 << 3));  // drop stale replies
}

MoteusBus::~MoteusBus() = default;

void MoteusBus::Cycle(const std::vector<MotorCommand>& commands, std::vector<MotorReply>* replies) {
    replies->clear();
    impl_->tx.resize(commands.size());
    for (size_t i = 0; i < commands.size(); ++i) {
        const MoteusFrame f = EncodeMoteusCommand(commands[i]);
        pi3hat::CanFrame& can = impl_->tx[i];
        can = {};
        can.id = f.arbitration_id;
        can.bus = f.bus;
        can.size = f.size;
        std::memcpy(can.data, f.data, f.size);
        can.expect_reply = f.reply_required;
        can.expected_reply_size = f.expected_reply_size;
    }

    const size_t received = impl_->Cycle(0);
    for (const MotorCommand& c : commands) {
        // Newest first: a late reply to the previous cycle comes in ahead.
        for (size_t i = received; i-- > 0;) {
            const pi3hat::CanFrame& can = impl_->rx[i];
            MoteusFrame f;
            f.arbitration_id = can.id;
            f.bus = can.bus;
            f.size = std::min<uint8_t>(can.size, sizeof(f.data));
            std::memcpy(f.data, can.data, f.size);
            MotorReply r;
            if (DecodeMoteusReply(f, c, &r)) { replies->push_back(r); break; }
        }
    }
}

}  // namespace turret
