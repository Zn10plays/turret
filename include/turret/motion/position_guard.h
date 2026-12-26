#pragma once
// Can the position readings be trusted?
//
// After its controller restarts, a moteus only knows the motor's angle. Behind
// the reducer the reading may then be off by a multiple of 1/gear_ratio rev (yaw
// 1/8, pitch 1/10), and the travel limits with it. Nothing on the bus tells, so
// this compares: if an axis reads the same as when it was last seen, all is
// well. Otherwise, or if that is not known, reason() says why, and the gimbal
// must not be armed until the operator has looked and Confirm()ed.
//
// An axis with starts_near_zero (pitch) is always near zero when the turret is
// switched on. So the first reading of a run of the program is right if it is
// within half a step of zero, wherever the axis was in an earlier run. Later in
// the run, a reading that has changed while the motors were away is a doubt like
// any other: their power may have failed with the axis far from zero.
//
// The position is also kept in a file, for restarts of the program. The file
// exists only while the axes are at rest; without it the position counts as
// unknown. While an axis waits to be confirmed the file says so instead, so that
// restarting the program is no way around it. Writing happens on a thread of its
// own, never on the caller's.
//
// Cannot notice: an axis turned by exactly the ambiguous step while it was off,
// and one with starts_near_zero that was not near zero after all.
//
// Used by the motion thread only.

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "turret/motion/gimbal.h"

namespace turret {

struct AxisPair { double yaw = 0, pitch = 0; };   // rev, gimbal frame

class PositionGuard {
public:
    using Clock = std::chrono::steady_clock;

    // `file` empty: not remembered across restarts. `enabled` false: always
    // trusts the readings and touches no file.
    PositionGuard(const std::string& file, bool enabled, const AxisConfig& yaw, const AxisConfig& pitch);
    ~PositionGuard();  // writes what is still pending

    // Empty if the position of both axes is trusted. Names only those in question.
    const std::string& reason() const { return reason_; }

    void Opened(AxisPair now);                    // motors (re)connected
    void Lost(const PositionLost& why);           // the gimbal noticed something
    void Track(Clock::time_point t, bool armed, AxisPair now);  // every cycle
    void Closing(bool at_rest, AxisPair now);     // motors about to be let go
    // The operator says `seen` is right. False if the axes are elsewhere now.
    bool Confirm(AxisPair seen, AxisPair now);

private:
    struct Axis {
        std::string name;             // as a sentence starts
        double step = 1;              // the position is known up to a multiple of this
        bool starts_near_zero = false;
        std::optional<double> known;  // last trusted reading
        std::string why;              // not empty: to be confirmed
    };

    void Check(Axis& axis, double now);
    std::string Doubts() const;
    void Update();                                // reason_ and file, from the axes
    void Load();
    void Save(const std::string& text);           // empty = remove the file
    void Writer();

    const std::string file_;
    const bool enabled_;
    Axis yaw_, pitch_;
    std::string reason_;
    bool opened_ = false;                         // at least once in this run
    AxisPair rest_{};                             // where it came to rest
    std::optional<Clock::time_point> rest_since_;
    bool saved_ = false;                          // there is a file,
    bool at_rest_saved_ = false;                  // with the present position

    std::mutex m_;                                // guards the rest
    std::condition_variable cv_;
    bool pending_ = false, stop_ = false;
    std::string to_save_;
    std::thread writer_;
};

}  // namespace turret
