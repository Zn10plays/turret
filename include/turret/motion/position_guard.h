#pragma once
// Can the position readings be trusted?
//
// After its controller restarts, a moteus only knows the motor's angle. Behind
// yaw's 8:1 reducer the reading may then be off by a multiple of 1/8 rev, and
// the travel limits with it. Nothing on the bus tells, so this compares: if the
// axes read the same as when they were last seen, all is well. Otherwise, or if
// that is not known, reason() says why, and the gimbal must not be armed until
// the operator has looked and Confirm()ed.
//
// The position is also kept in a file, for restarts of the program. The file
// exists only while the axes are at rest; without it the position counts as
// unknown. Writing happens on a thread of its own, never on the caller's.
//
// Cannot notice: an axis turned by exactly the ambiguous step while it was off.
//
// Used by the motion thread only.

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace turret {

struct AxisPair { double yaw = 0, pitch = 0; };   // rev, gimbal frame

class PositionGuard {
public:
    using Clock = std::chrono::steady_clock;

    // `file` empty: not remembered across restarts. `enabled` false: always
    // trusts the readings and touches no file.
    PositionGuard(const std::string& file, bool enabled);
    ~PositionGuard();  // writes what is still pending

    // Empty if the position is trusted.
    const std::string& reason() const { return reason_; }

    void Opened(AxisPair now);                    // motors (re)connected
    void Lost(const std::string& why);            // the gimbal noticed something
    void Track(Clock::time_point t, bool armed, AxisPair now);  // every cycle
    void Closing(bool at_rest, AxisPair now);     // motors about to be let go
    // The operator says `seen` is right. False if the axes are elsewhere now.
    bool Confirm(AxisPair seen, AxisPair now);

private:
    void Save(std::optional<AxisPair> p);         // nullopt = remove the file
    void Writer();

    const std::string file_;
    const bool enabled_;
    std::string reason_;
    std::optional<AxisPair> known_;               // last trusted reading
    AxisPair rest_{};                             // where it came to rest
    std::optional<Clock::time_point> rest_since_;
    bool saved_ = false;

    std::mutex m_;                                // guards the rest
    std::condition_variable cv_;
    bool pending_ = false, stop_ = false;
    std::optional<AxisPair> to_save_;
    std::thread writer_;
};

}  // namespace turret
