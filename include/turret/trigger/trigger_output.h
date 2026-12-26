#pragma once
// The PWM output that drives the launcher's trigger motor.
//
//   released   duty 0
//   pressed    min_duty at the start of the press .. max_duty all the way
//
// The motion thread calls Set() every cycle and passes 0 unless the gimbal is
// armed and a person presses the trigger. The output must go to 0 by itself if
// Set() stops coming for kDeadman, or if this program dies in any way.

#include <chrono>
#include <memory>

#include "turret/core/config.h"
#include "turret/core/state.h"

namespace turret {

class TriggerOutput {
public:
    static constexpr std::chrono::milliseconds kDeadman{100};
    virtual ~TriggerOutput() = default;       // leaves the output at 0
    virtual void Set(double value) = 0;       // 0..1; quick, never blocks
    virtual TriggerStatus status() const = 0; // `source` is left empty
};

// Duty for a trigger value: 0 for anything not above 0 (NaN too).
double TriggerDuty(const TriggerConfig& config, double value);

// Never fails: if the output can't be used, status() says why and Set() does
// nothing. Call it before any thread exists (it may fork a helper process).
std::unique_ptr<TriggerOutput> OpenTriggerOutput(const TriggerConfig& config);

}  // namespace turret
