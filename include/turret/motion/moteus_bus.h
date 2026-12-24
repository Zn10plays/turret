#pragma once
// The real motors: moteus controllers behind an mjbots pi3hat. Only built with
// TURRET_WITH_MOTEUS; use OpenMotorBus("moteus") rather than this directly.
//
// Works synchronously on the calling thread and busy-waits about 1 ms per
// Cycle(). Needs /dev/mem (root) and is exclusive: one per machine, enforced by
// the pi3hat library's lock file. Destroying it frees the hat.

#include "turret/motion/motor_bus.h"

namespace turret {

class MoteusBus : public MotorBus {
public:
    MoteusBus();  // throws std::runtime_error if the hat is missing or in use
    ~MoteusBus() override;
    void Cycle(const std::vector<MotorCommand>& commands, std::vector<MotorReply>* replies) override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace turret
