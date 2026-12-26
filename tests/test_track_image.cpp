#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <time.h>

#include <iostream>
#include <numeric>

#include <opencv2/core/utility.hpp>

#include "track_canvas.h"
#include "turret/track/image_tracker.h"

using namespace turret::track;
using Catch::Approx;

namespace {

// Follows a moving target the way Follower does, with a prediction that is a
// little off, and collects the errors.
struct Run {
    ImageTracker t;
    double x = 0, y = 0, dt = 1 / 60.0;
    int lost = 0, frames = 0;
    double worst = 0, sum2 = 0, sum_x = 0, sum_y = 0;
    ImageTracker::Found last;

    void Step(const GrayImage& im, double tx, double ty) {
        last = t.Find(im, tx + 3, ty - 2);
        ++frames;
        if (!last.ok) { ++lost; return; }
        t.Accept(im, last, dt);
        const double e = std::hypot(last.x - tx, last.y - ty);
        worst = std::max(worst, e);
        sum2 += e * e;
        sum_x += last.x - tx;
        sum_y += last.y - ty;
    }
    int n() const { return std::max(frames - lost, 1); }
    double rms() const { return std::sqrt(sum2 / n()); }
    // Always the same way off: does no harm, it is still a point on the target.
    double offset() const { return std::hypot(sum_x, sum_y) / n(); }
    double jitter() const { return std::sqrt(std::max(rms() * rms() - offset() * offset(), 0.0)); }
};

}  // namespace

TEST_CASE("a window shows the picture at any position and scale") {
    // A ramp has the same value everywhere, whatever the scale.
    Canvas c(300, 200, 0);
    for (int y = 0; y < 200; ++y) for (int x = 0; x < 300; ++x) c.v[size_t(y) * 300 + x] = 10 + 0.5f * x + 0.25f * y;
    const GrayImage im = c.Image();
    static Window w;
    for (const double scale : {0.5, 1.0, 1.7}) {
        Cut(im, 140.3, 100.8, scale, &w);
        for (const int k : {40, 64, 77, 90}) {
            const double x = w.PictureX(k), y = w.PictureY(128 - k);
            CHECK(w.at(k, 128 - k) == Approx(10 + 0.5 * x + 0.25 * y).margin(0.6));
        }
    }
    // Off the edge, and entirely outside.
    Cut(im, 0, 0, 1, &w);
    CHECK((w.x0 == 64 && w.y0 == 64 && w.x1 == 128));
    CHECK(w.at(0, 0) == Approx(10).margin(0.6));
    for (const double x : {-500.0, 900.0}) { Cut(im, x, 5000, 9, &w); CHECK((w.empty() || w.y1 <= w.y0)); }
    Cut(im, 150, 100, 10, &w);
    CHECK(w.at(64, 64) == Approx(10 + 75 + 25).margin(1));
}

TEST_CASE("sixteen bit pictures") {
    std::vector<uint16_t> px(100 * 100, 800);
    turret::camera::Frame f;
    f.data = reinterpret_cast<const uint8_t*>(px.data());
    f.width = f.height = 100;
    f.stride = 200;
    f.pixel_format = "Mono12";
    GrayImage im;
    REQUIRE(ToGray(f, &im));
    static Window w;
    Cut(im, 50, 50, 0.5, &w);
    CHECK(w.at(64, 64) == Approx(50));
    f.pixel_format = "Mono12p";
    CHECK_FALSE(ToGray(f, &im));
}

TEST_CASE("a balloon on a plain background, dark or bright, large or small") {
    const double r = GENERATE(2.5, 8.0, 25.0, 70.0), level = GENERATE(40.0, 230.0);
    CAPTURE(r, level);
    Run run;
    for (int i = 0; i < 60; ++i) {
        Canvas c(640, 480, 140);
        const double x = 200 + 3.3 * i, y = 240 + 40 * std::sin(i * 0.1);
        c.Ball(x, y, r, level);
        c.rng.seed(unsigned(i));
        const GrayImage im = c.Image(4);
        // Clicked not quite in the middle.
        if (i == 0) REQUIRE(run.t.Start(im, x + 0.5 * r + 2, y - 0.4 * r));
        else run.Step(im, x, y);
    }
    CHECK(run.lost == 0);
    CHECK(run.jitter() < 0.15);
    CHECK(run.offset() < 0.3 + 0.01 * r);     // the shading of the ball
    CHECK(run.worst < 0.6 + 0.01 * r);
    CHECK(run.t.size() == Approx(2 * r).epsilon(0.12).margin(1));
    CHECK(run.last.confidence > 0.5);
}

TEST_CASE("a balloon that comes closer") {
    Run run;
    const bool cluttered = GENERATE(false, true);
    CAPTURE(cluttered);
    double r = 12;
    for (int i = 0; i < 150; ++i) {
        r = 12 * std::pow(6.0, i / 150.0);
        Canvas c(640, 480, 140);
        if (cluttered) c.Clutter(110, 190);
        c.Ball(300 + 0.4 * i, 250, r, 35);
        const GrayImage im = c.Image(3);
        if (i == 0) REQUIRE(run.t.Start(im, 300, 250));
        else run.Step(im, 300 + 0.4 * i, 250);
    }
    CHECK(run.lost <= (cluttered ? 2 : 0));       // single pictures are bridged
    CHECK(run.worst < (cluttered ? 12 : 2));
    CHECK(run.t.size() == Approx(2 * r).epsilon(cluttered ? 0.35 : 0.1));
}

TEST_CASE("before a busy background it is recognised by its looks") {
    Run run;
    for (int i = 0; i < 100; ++i) {
        Canvas c(640, 480, 0);
        c.Clutter(60, 220);
        const double x = 180 + 2.5 * i, y = 240 + 30 * std::sin(i * 0.08);
        c.Ball(x, y, 22, 30);
        const GrayImage im = c.Image(3);
        if (i == 0) REQUIRE(run.t.Start(im, x, y));
        else run.Step(im, x, y);
    }
    CHECK(run.lost < 3);
    CHECK(run.rms() < 2);
    CHECK(run.worst < 5);
}

TEST_CASE("a large target that fills the place clicked") {
    Run run;
    for (int i = 0; i < 40; ++i) {
        Canvas c(640, 480, 0);
        c.Clutter(60, 220);
        c.Ball(300 + 2 * i, 240, 90, 40, 0.02);
        const GrayImage im = c.Image(3);
        if (i == 0) REQUIRE(run.t.Start(im, 300, 240));
        else run.Step(im, 300 + 2 * i, 240);
    }
    CHECK(run.lost == 0);
    CHECK(run.worst < 5);
}

TEST_CASE("over a horizon and past other balloons") {
    Run run;
    for (int i = 0; i < 100; ++i) {
        Canvas c(640, 480, 150);
        c.Box(0, 240, 640, 480, 75);
        c.Ball(330, 200, 20, 235);        // of the other colour, passed close by
        const double x = 200 + 2 * i, y = 160 + 1.6 * i;
        c.Ball(x, y, 20, 30);
        const GrayImage im = c.Image(3);
        if (i == 0) REQUIRE(run.t.Start(im, x, y));
        else run.Step(im, x, y);
    }
    CHECK(run.lost < 5);
    CHECK(run.worst < 5);
}

TEST_CASE("brightness changes at once") {
    Run run;
    for (int i = 0; i < 90; ++i) {
        const double gain = i < 30 ? 1 : i < 60 ? 0.45 : 1.6;
        Canvas c(640, 480, 140);
        c.Ball(320 + i, 240, 24, 50);
        const GrayImage im = c.Image(3, gain);
        if (i == 0) REQUIRE(run.t.Start(im, 320, 240));
        else run.Step(im, 320 + i, 240);
    }
    CHECK(run.lost == 0);
    CHECK(run.worst < 1);
}

TEST_CASE("low contrast") {
    Run run;
    for (int i = 0; i < 80; ++i) {
        Canvas c(640, 480, 120);
        c.Ball(300 + i, 240, 20, 104, 0.02);
        const GrayImage im = c.Image(3);
        if (i == 0) REQUIRE(run.t.Start(im, 303, 238));
        else run.Step(im, 300 + i, 240);
    }
    CHECK(run.lost == 0);
    CHECK(run.rms() < 0.7);
}

TEST_CASE("hidden, it is not found, not replaced by what hides it, and found again") {
    Run run;
    const auto draw = [](double x, bool hidden) {
        Canvas c(640, 480, 140);
        c.Ball(x, 240, 20, 40);
        if (hidden) c.Box(250, 100, 400, 400, 90);
        return c;
    };
    for (int i = 0; i < 30; ++i) {
        Canvas c = draw(320, false);
        const GrayImage im = c.Image(3);
        if (i == 0) REQUIRE(run.t.Start(im, 320, 240));
        else run.Step(im, 320, 240);
    }
    REQUIRE(run.lost == 0);
    for (int i = 0; i < 40; ++i) {
        Canvas c = draw(320, true);
        CHECK_FALSE(run.t.Find(c.Image(3), 320, 240, 150).ok);
    }
    // It comes out somewhere else.
    Canvas c = draw(500, true);
    ImageTracker::Found f;
    int tries = 0;
    while (!f.ok && ++tries < 30) f = run.t.Find(c.Image(3), 320, 240, 250);
    CAPTURE(tries);
    REQUIRE(f.ok);
    CHECK(std::hypot(f.x - 500, f.y - 240) < 1);
}

TEST_CASE("leaving the picture") {
    Run run;
    double error_half_out = 99;
    bool partly = false, gone = false;
    for (int i = 0; i <= 80; ++i) {
        Canvas c(640, 480, 140);
        const double x = 60 - i;          // the centre crosses the edge at i = 60
        c.Ball(x, 240, 20, 40);
        const GrayImage im = c.Image(3);
        if (i == 0) { REQUIRE(run.t.Start(im, x, 240)); continue; }
        const auto f = run.t.Find(im, x, 240);
        if (i <= 50) REQUIRE(f.ok);
        if (i == 52) { partly = f.partly; error_half_out = std::hypot(f.x - x, f.y - 240); }
        if (i == 80) gone = !f.ok;
        if (f.ok) run.t.Accept(im, f, 1 / 60.0);
    }
    CHECK(partly);
    CHECK(error_half_out < 4);
    CHECK(gone);
}

TEST_CASE("nothing to follow") {
    ImageTracker t;
    Canvas c(640, 480, 120);
    CHECK_FALSE(t.Start(c.Image(4), 300, 200));
    CHECK_FALSE(t.Start(c.Image(0), 0, 0));
}

namespace {
// Of this thread only, so that a busy machine doesn't count.
double CpuMs() {
    timespec t;
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
    return t.tv_sec * 1e3 + t.tv_nsec * 1e-6;
}
}  // namespace

// Cost per picture; run by hand: test_track_image "[bench]"
TEST_CASE("time per picture", "[.bench]") {
    cv::setNumThreads(1);
    struct Case { const char* name; int w, h; double r; bool clutter; };
    for (const Case& k : {Case{"640x480, plain, 50 px", 640, 480, 25, false}, Case{"640x480, busy, 50 px", 640, 480, 25, true},
                          Case{"640x480, plain, 200 px", 640, 480, 100, false}, Case{"2048x1088, busy, 400 px", 2048, 1088, 200, true}}) {
        Canvas c(k.w, k.h, 140);
        if (k.clutter) c.Clutter(60, 220);
        c.Ball(k.w / 2, k.h / 2, k.r, 40);
        const GrayImage im = c.Image(3);
        ImageTracker t;
        REQUIRE(t.Start(im, k.w / 2, k.h / 2));
        for (const double radius : {0.0, 300.0}) {
            // radius: lost, all places of the wider search are looked at.
            Canvas empty(k.w, k.h, 140);
            empty.Clutter(60, 220, 12, 9);
            const GrayImage other = empty.Image(3);
            std::vector<double> ms;
            for (int i = 0; i < 300; ++i) {
                const double t0 = CpuMs();
                const auto f = t.Find(radius > 0 ? other : im, k.w / 2, k.h / 2, radius);
                if (radius == 0) t.Accept(im, f, 0.01);
                ms.push_back(CpuMs() - t0);
            }
            const double mean = std::accumulate(ms.begin(), ms.end(), 0.0) / ms.size();
            std::sort(ms.begin(), ms.end());
            std::cout << k.name << (radius > 0 ? ", searching" : "") << ": mean " << mean << " ms, 95 % " << ms[285]
                      << " ms, worst " << ms.back() << " ms\n";
        }
    }
}
