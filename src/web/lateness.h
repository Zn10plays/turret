#pragma once
// How late a message is. When the network stalls, everything sent meanwhile
// arrives at once afterwards: a click on "arm" could then undo a stop that came
// another way.
//
// The browser's clock is not ours. So the fastest message of the last 10 to 20 s
// counts as on time, and the others are compared with it.

#include <algorithm>
#include <chrono>
#include <limits>

namespace turret::web {

class Lateness {
public:
    using Clock = std::chrono::steady_clock;

    // `sent_ms`: when it was sent, by the sender's clock. Returns ms.
    double Of(double sent_ms, Clock::time_point arrival) {
        const double offset = std::chrono::duration<double, std::milli>(arrival.time_since_epoch()).count() - sent_ms;
        if (arrival - began_ > std::chrono::seconds(10)) {
            before_ = best_;
            best_ = offset;
            began_ = arrival;
        }
        best_ = std::min(best_, offset);
        return offset - std::min(best_, before_);
    }

private:
    static constexpr double kNone = std::numeric_limits<double>::infinity();
    Clock::time_point began_{};
    double best_ = kNone, before_ = kNone;
};

}  // namespace turret::web
