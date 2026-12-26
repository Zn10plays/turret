#pragma once
// The "sysfs" trigger output: the Pi's hardware PWM, plus a DIR pin held low.
//
// Hardware PWM goes on running when a program dies, so a helper process, forked
// here, writes the duty. It switches the PWM off when no value has come for
// kDeadman and when turretd is gone. If the helper itself dies, turretd
// switches it off. If both are killed at once, ExecStopPost in
// deploy/turret.service does.

#include <sys/types.h>
#include <unistd.h>

#include <functional>
#include <memory>
#include <string>

#include "turret/trigger/trigger_output.h"

namespace turret {

// Requests the pin as an output, low. Returns a descriptor: the pin stays low
// until every copy of it is closed. -1 with *error if that fails.
int HoldGpioLow(int gpio, std::string* error);

// Where the hardware is. Tests put a folder and fakes here.
struct PwmHardware {
    std::string pwm_class = "/sys/class/pwm";
    std::string device_tree = "/proc/device-tree";
    std::function<int(int gpio, std::string* error)> hold_low = HoldGpioLow;
    // Also used by the helper: only async-signal-safe calls.
    ssize_t (*write)(int fd, const void* data, size_t size, off_t offset) = ::pwrite;
};

std::unique_ptr<TriggerOutput> OpenPwmOutput(const TriggerConfig& config, const PwmHardware& hardware = {});

}  // namespace turret
