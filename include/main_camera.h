#pragma once
// Main camera: driven by a PWM signal on the UT header (pigpio).
// Header pinout (top = toward ethernet): GND, PWM, DIR (must stay LOW).

namespace turret {

class MainCamera {
public:
    // pigpio must already be initialised (gpioInitialise) by the caller.
    bool Initialize();
    // value 0..1 -> duty in [MIN_DUTY, MAX_DUTY]; 0 turns the output off.
    void Set(float value);
    void Off() { Set(0.0f); }
    float value() const { return value_; }

private:
    bool ready_ = false;
    float value_ = 0.0f;
};

}  // namespace turret
