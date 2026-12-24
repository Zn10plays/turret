#include "main_camera.h"

#include <algorithm>
#include <iostream>

#include <pigpio.h>

#include "constants.h"

namespace turret {

namespace T = Constants::Trigger;

bool MainCamera::Initialize() {
    const int status = gpioSetPWMfrequency(T::TRIGGER_GPIO_PIN, T::DEFAULT_FREQ_HZ);
    if (status < 0) {
        std::cerr << "[MainCamera] Error setting pwm frequency: " << status << "\n";
        return false;
    }
    gpioSetMode(T::DIR_GPIO_PIN, PI_OUTPUT);
    gpioWrite(T::DIR_GPIO_PIN, 0);  // DIR must always be LOW

    // Range is 0 (off) to 255 (fully on).
    gpioPWM(T::TRIGGER_GPIO_PIN, 0);
    ready_ = true;
    return true;
}

void MainCamera::Set(float value) {
    value_ = std::clamp(value, 0.0f, 1.0f);
    if (!ready_) return;

    const float duty_fraction = value_ * (T::MAX_DUTY - T::MIN_DUTY) + T::MIN_DUTY;
    const int duty = static_cast<int>(duty_fraction * 255.0f);
    gpioPWM(T::TRIGGER_GPIO_PIN, value_ > 0.0f ? duty : 0);
}

}  // namespace turret
