#include "turret/motion/motor_bus.h"

#include <stdexcept>

#include "turret/motion/sim_motor_bus.h"
#ifdef TURRET_WITH_MOTEUS
#include "turret/motion/moteus_bus.h"
#endif

namespace turret {

std::unique_ptr<MotorBus> OpenMotorBus(const std::string& driver) {
    if (driver == "sim") return std::make_unique<SimMotorBus>();
    if (driver == "none") throw std::runtime_error("motors are disabled (motion.driver: none)");
    if (driver == "moteus") {
#ifdef TURRET_WITH_MOTEUS
        return std::make_unique<MoteusBus>();
#else
        throw std::runtime_error("this build has no moteus support (TURRET_WITH_MOTEUS is off)");
#endif
    }
    throw std::runtime_error("unknown motion.driver '" + driver + "' (moteus, sim or none)");
}

}  // namespace turret
