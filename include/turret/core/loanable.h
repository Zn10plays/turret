#pragma once
// A piece of hardware the service can hand to another process and take back
// (`turretctl borrow motors -- ./my_test`). Implemented by MotionController
// ("motors") and CameraManager ("cameras"); driven by the LoanBroker.
// Calls come from a broker thread, never two at once for the same device, and
// may block for a few seconds.

#include <string>

namespace turret {

class Loanable {
public:
    virtual ~Loanable() = default;
    virtual std::string loan_name() const = 0;
    // Close the hardware completely. On refusal (e.g. armed) return false,
    // set *why, and change nothing.
    virtual bool Release(const std::string& borrower, std::string* why) = 0;
    // The borrower is gone: open the hardware again (always comes back Safe).
    virtual void Reclaim() = 0;
};

}  // namespace turret
