#include "turret/trigger/trigger_output.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>

using namespace turret;
using Catch::Approx;

TEST_CASE("duty: 0 released, 40 % at the start of the press, 55 % all the way") {
    const TriggerConfig c;
    CHECK(TriggerDuty(c, 0) == 0);
    CHECK(TriggerDuty(c, -1) == 0);
    CHECK(TriggerDuty(c, std::nan("")) == 0);
    CHECK(TriggerDuty(c, 1e-9) == Approx(0.40));
    CHECK(TriggerDuty(c, 0.5) == Approx(0.475));
    CHECK(TriggerDuty(c, 1) == Approx(0.55));
    CHECK(TriggerDuty(c, 5) == Approx(0.55));
}
