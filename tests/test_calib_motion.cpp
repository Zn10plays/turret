#include "calib_sim.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

using namespace turret;
using Catch::Matchers::ContainsSubstring;

namespace {
CameraModel Guess(double lens_mm = 8) {
    CameraModel m = CameraModel::FromLens(2048, 1088, lens_mm, 5.5);
    m.crosshair = TrueCamera().crosshair;   // clicked by the operator, independent of the lens
    return m;
}
}  // namespace

TEST_CASE("the fast preset (640x480) is enough for focal length and roll") {
    const CameraModel truth = TrueCamera();
    REQUIRE(WorstMiss(truth, Guess(), 290, 210) > 14);   // what it was before
    for (double pitch : {0.0, 0.08}) {
        double sum = 0;
        for (unsigned seed = 1; seed <= 20; ++seed) {
            LookOptions o;
            o.seed = seed;
            const MotionFit fit = SolveMotion(Looks(truth, {0.05, pitch}, o), Guess(), false);
            INFO("seed " << seed << " pitch " << pitch << " f " << fit.model.fx << " roll " << fit.model.mount_roll
                         << " " << fit.error);
            REQUIRE(fit.ok);
            // The distortion makes the lens a bit shorter off the middle.
            CHECK(std::abs(fit.model.fx / truth.fx - 1) < 0.012);
            CHECK(std::abs(fit.model.mount_roll - truth.mount_roll) < 0.4);
            CHECK_FALSE(fit.edges_solved);
            CHECK(fit.model.distortion[0] == 0);
            CHECK(fit.model.cx == 1023.5);
            sum += WorstMiss(truth, fit.model, 290, 210);
        }
        // An object above the axes shows the tilt of the camera better.
        CHECK(sum / 20 < (pitch > 0 ? 4 : 9));
    }
}

TEST_CASE("with the full sensor the edges are right too") {
    const CameraModel truth = TrueCamera();
    LookOptions o;
    o.half_width = 930;
    o.half_height = 480;
    o.columns = 15;
    o.rows = 9;
    for (unsigned seed = 1; seed <= 10; ++seed) {
        o.seed = seed;
        const MotionFit fit = SolveMotion(Looks(truth, {0, 0.02}, o), Guess(), false);
        INFO("seed " << seed << " f " << fit.model.fx << " k1 " << fit.model.distortion[0] << " cx " << fit.model.cx
                     << " miss " << WorstMiss(truth, fit.model, 930, 480) << " " << fit.error);
        REQUIRE(fit.ok);
        CHECK(fit.edges_solved);
        CHECK(std::abs(fit.model.fx / truth.fx - 1) < 0.008);
        CHECK(std::abs(fit.model.mount_roll - truth.mount_roll) < 0.2);
        CHECK(fit.model.distortion[0] < -0.05);
        CHECK(WorstMiss(truth, fit.model, 930, 480) < 8);
        CHECK(WorstMiss(truth, Guess(), 930, 480) > 30);   // what it was before
    }
}

TEST_CASE("half of the full sensor covered: the lens' distortion doesn't look like a mistake") {
    const CameraModel truth = TrueCamera();
    LookOptions o;
    o.half_width = 930;
    o.half_height = 480;
    o.columns = 16;
    o.rows = 8;
    for (unsigned seed = 1; seed <= 5; ++seed)
        for (int start = 0; start < 64; start += 16) {
            o.seed = seed;
            const std::vector<MotionSample> all = Looks(truth, {0, 0.03}, o);
            const std::vector<MotionSample> half(all.begin() + start, all.begin() + start + 64);
            const MotionFit fit = SolveMotion(half, Guess(), false);
            INFO("seed " << seed << " start " << start << " f " << fit.model.fx << " " << fit.error);
            REQUIRE(fit.ok);
            CHECK_FALSE(fit.edges_solved);
            CHECK(std::abs(fit.model.fx / truth.fx - 1) < 0.015);
        }
}

TEST_CASE("one look in eight at something else does no harm, any first guess will do") {
    const CameraModel truth = TrueCamera();
    LookOptions o;
    o.outliers = 0.12;
    for (double lens : {3.0, 8.0, 50.0})
        for (unsigned seed = 1; seed <= 10; ++seed) {
            o.seed = seed;
            const MotionFit fit = SolveMotion(Looks(truth, {0.49, 0.05}, o), Guess(lens), false);
            INFO("seed " << seed << " " << fit.error << " outliers " << fit.outliers);
            REQUIRE(fit.ok);
            CHECK(std::abs(fit.model.fx / truth.fx - 1) < 0.015);
            CHECK(std::abs(fit.model.mount_roll - truth.mount_roll) < 0.5);
        }
}

TEST_CASE("a camera mounted on its side or upside down") {
    for (double roll : {91.0, -178.0}) {
        CameraModel truth = TrueCamera();
        truth.mount_roll = roll;
        const MotionFit fit = SolveMotion(Looks(truth, {0, 0}), Guess(), false);
        REQUIRE(fit.ok);
        CHECK(std::abs(std::remainder(fit.model.mount_roll - roll, 360.0)) < 0.4);
    }
}

TEST_CASE("a checkerboard's lens data stays, only the mount is solved") {
    const CameraModel truth = TrueCamera();
    CameraModel board = truth;
    board.mount_yaw = board.mount_pitch = board.mount_roll = 0;
    board.source = "board";
    board.error_px = 0.2;
    LookOptions o;
    o.half_width = 900;
    o.half_height = 480;
    const MotionFit fit = SolveMotion(Looks(truth, {0, 0.05}, o), board, true);
    INFO(fit.error);
    REQUIRE(fit.ok);
    CHECK(fit.model.fx == truth.fx);
    CHECK(fit.model.distortion == truth.distortion);
    CHECK(fit.model.source == "board");
    CHECK(fit.model.error_px == 0.2);
    CHECK(fit.model.mount_known);
    CHECK(std::abs(fit.model.mount_roll - truth.mount_roll) < 0.2);
    CHECK(WorstMiss(truth, fit.model, 930, 480) < 4);

    // The lens was changed since, or the object is so near that the camera's
    // own movement counts.
    board.fx = board.fy = truth.fx * 1.06;
    const MotionFit bad = SolveMotion(Looks(truth, {0, 0.05}, o), board, true);
    CHECK_FALSE(bad.ok);
    CHECK_THAT(bad.error, ContainsSubstring("focal length"));
}

TEST_CASE("what the data doesn't show is not made up") {
    const CameraModel truth = TrueCamera();
    // Level object, a small part of the picture: mount yaw and pitch look just
    // like another direction of the object.
    const MotionFit fit = SolveMotion(Looks(truth, {0, 0}), Guess(), false);
    REQUIRE(fit.ok);
    CHECK(std::abs(fit.model.mount_yaw) < 3);
    CHECK(std::abs(fit.model.mount_pitch) < 3);

    LookOptions still;
    still.half_width = still.half_height = 0;
    const MotionFit none = SolveMotion(Looks(truth, {0, 0}, still), Guess(), false);
    CHECK_FALSE(none.ok);
    CHECK_THAT(none.error, ContainsSubstring("move the gimbal further"));

    LookOptions little;
    little.half_width = little.half_height = 8;
    CHECK_FALSE(SolveMotion(Looks(truth, {0, 0}, little), Guess(), false).ok);

    LookOptions few;
    few.columns = few.rows = 3;
    CHECK_FALSE(SolveMotion(Looks(truth, {0, 0}, few), Guess(), false).ok);
}

TEST_CASE("a near object makes the lens look longer, a far one doesn't") {
    const CameraModel truth = TrueCamera();
    const auto measure = [&](double distance) {
        std::vector<MotionSample> looks;
        for (int i = -4; i <= 4; ++i)
            for (int j = -3; j <= 3; ++j) {
                const double yaw = 0.02 * i, pitch = 0.02 * j, a = yaw * kTestTau, b = pitch * kTestTau;
                // The camera is 10 cm in front of the axes, the object straight ahead.
                const double x = -0.1 * std::sin(a) * std::cos(b), y = 0.1 * std::sin(b);
                const double z = distance - 0.1 * std::cos(a) * std::cos(b);
                const Angles seen{std::atan2(x, z) / kTestTau, std::atan2(-y, std::hypot(x, z)) / kTestTau};
                looks.push_back({{yaw, pitch}, *truth.Project(seen, {yaw, pitch})});
            }
        const MotionFit fit = SolveMotion(looks, Guess(), false);
        REQUIRE(fit.ok);
        return fit.model.fx / truth.fx;
    };
    const double far = measure(1000);
    CHECK(measure(3) / far > 1.025);
    CHECK(measure(10) / far < 1.012);
}

TEST_CASE("an object that moved is refused") {
    const CameraModel truth = TrueCamera();
    std::vector<MotionSample> looks = Looks(truth, {0, 0});
    const std::vector<MotionSample> moved = Looks(truth, {0.03, 0.01});
    // The second half of the looks, in no particular place of the picture.
    for (size_t i = 0; i < looks.size(); i += 2) looks[i] = moved[i];
    const MotionFit fit = SolveMotion(looks, Guess(), false);
    CHECK_FALSE(fit.ok);
    CHECK_THAT(fit.error, ContainsSubstring("did the object move"));

    // Slowly drifting by 6 degrees while the rows are covered one by one twice.
    looks.clear();
    for (int pass = 0; pass < 2; ++pass)
        for (int i = 0; i < 63; ++i) {
            const double t = (pass * 63 + i) / 126.0;
            looks.push_back(Looks(truth, {0.017 * t, 0}, {})[i]);
        }
    CHECK_FALSE(SolveMotion(looks, Guess(), false).ok);

    // A motor that turns the wrong way round gives a mirrored picture.
    looks = Looks(truth, {0, 0});
    for (MotionSample& s : looks) s.gimbal.yaw = -s.gimbal.yaw;
    CHECK_FALSE(SolveMotion(looks, Guess(), false).ok);
}
