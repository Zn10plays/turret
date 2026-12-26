#include "turret/trigger/trigger_output.h"

#include <algorithm>

#include "turret/trigger/pwm_output.h"

namespace turret {
namespace {

// Stands in for the real output: tests, development, driver "none".
class PretendOutput : public TriggerOutput {
public:
    explicit PretendOutput(const TriggerConfig& c) : config_(c) {
        status_.driver = c.driver;
        status_.available = c.driver == "sim";
        if (c.driver == "none") status_.error = "switched off in the config";
    }
    void Set(double value) override {
        if (!status_.available) return;
        status_.duty = TriggerDuty(config_, value);
        status_.value = status_.duty > 0 ? std::min(value, 1.0) : 0;
    }
    TriggerStatus status() const override { return status_; }

private:
    const TriggerConfig config_;
    TriggerStatus status_;
};

}  // namespace

double TriggerDuty(const TriggerConfig& c, double value) {
    if (!(value > 0)) return 0;
    return c.min_duty + std::min(value, 1.0) * (c.max_duty - c.min_duty);
}

std::unique_ptr<TriggerOutput> OpenTriggerOutput(const TriggerConfig& config) {
    if (config.driver == "sysfs") return OpenPwmOutput(config);
    return std::make_unique<PretendOutput>(config);
}

}  // namespace turret
