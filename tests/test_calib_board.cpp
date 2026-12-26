// Lens calibration from a printed board: with corners of known position, and
// with rendered pictures through turret_calibrate itself.
#include "calib_sim.h"
#include "turret/calib/board.h"

#include <sys/wait.h>
#include <unistd.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <regex>

using namespace turret;
using Catch::Matchers::ContainsSubstring;
namespace fs = std::filesystem;

namespace {

// Where the board is: centre in mm in front of the camera, tilt in degrees
// (about the picture's x and y axis).
struct Place { double x, y, z, tilt_x, tilt_y; };

struct Plane {
    Vec3 origin, right, down;   // of the board, camera frame

    Plane(const Place& p, double width, double height) {
        const double a = p.tilt_x * kTestTau / 360, b = p.tilt_y * kTestTau / 360;
        right = {std::cos(b), 0, -std::sin(b)};
        down = {std::sin(a) * std::sin(b), std::cos(a), std::sin(a) * std::cos(b)};
        for (int i = 0; i < 3; ++i)
            origin[i] = (i == 0 ? p.x : i == 1 ? p.y : p.z) - right[i] * width / 2 - down[i] * height / 2;
    }
    Vec3 At(double x, double y) const {
        Vec3 v;
        for (int i = 0; i < 3; ++i) v[i] = origin[i] + right[i] * x + down[i] * y;
        const double n = std::hypot(v[0], v[1], v[2]);
        return {v[0] / n, v[1] / n, v[2] / n};
    }
};

CameraModel Camera(double scale = 1) {
    CameraModel m = TrueCamera();
    m.mount_yaw = m.mount_pitch = m.mount_roll = 0;
    m.width = static_cast<int>(m.width * scale);
    m.height = static_cast<int>(m.height * scale);
    m.fx *= scale;
    m.fy *= scale;
    m.cx = (m.cx + 0.5) * scale - 0.5;
    m.cy = (m.cy + 0.5) * scale - 0.5;
    return m;
}

// The corners as a camera would see them.
BoardView Seen(const CameraModel& m, const BoardSpec& s, const Place& place, std::mt19937& rng, double noise) {
    std::normal_distribution<float> n(0, static_cast<float>(noise));
    const Plane plane(place, (s.columns - 1) * s.square_mm, (s.rows - 1) * s.square_mm);
    BoardView v;
    for (int y = 0; y < s.rows; ++y)
        for (int x = 0; x < s.columns; ++x) {
            const auto p = m.HeadToPixel(plane.At(x * s.square_mm, y * s.square_mm));
            if (!p || p->x < 0 || p->y < 0 || p->x > m.width - 1 || p->y > m.height - 1) continue;
            v.object.emplace_back(x * s.square_mm, y * s.square_mm, 0);
            v.image.emplace_back(p->x + n(rng), p->y + n(rng));
        }
    return v;
}

// Pictures as somebody would take them: all over the picture, tilted.
const std::vector<Place> kPlaces = {
    {0, 0, 420, 0, 0},       {-170, -70, 420, 25, 0},  {170, -70, 420, 0, 30},  {-170, 70, 420, -25, 10},
    {170, 70, 420, 10, -30}, {0, 0, 330, 35, 20},      {-80, 0, 330, -20, 35},  {90, 20, 340, 20, -35},
    {0, -70, 450, -35, 0},   {0, 70, 450, 35, 0},      {-230, 0, 480, 0, -30},  {230, 0, 480, 5, 30},
};

struct TempDir {
    fs::path path;
    TempDir() {
        std::string t = (fs::temp_directory_path() / "turret-board-XXXXXX").string();
        path = mkdtemp(t.data());
    }
    ~TempDir() { fs::remove_all(path); }
    std::string File(const std::string& name) const { return (path / name).string(); }
};

// Takes pictures of a board on a grey wall. Each pixel is the mean of 9 points.
class Photographer {
public:
    explicit Photographer(const CameraModel& m) : m_(m), rays_(m.height * kFine, m.width * kFine) {
        // Directions change slowly: exact on a grid, in between interpolated.
        constexpr int kStep = 8;
        cv::Mat_<cv::Vec3f> grid(m.height / kStep + 2, m.width / kStep + 2);
        for (int y = 0; y < grid.rows; ++y)
            for (int x = 0; x < grid.cols; ++x) {
                const Vec3 v = m.PixelToHead({static_cast<double>(x * kStep), static_cast<double>(y * kStep)});
                grid(y, x) = {static_cast<float>(v[0] / v[2]), static_cast<float>(v[1] / v[2]), 1};
            }
        for (int y = 0; y < rays_.rows; ++y)
            for (int x = 0; x < rays_.cols; ++x) {
                const double gx = std::max(0.0, ((x + 0.5) / kFine - 0.5) / kStep), gy = std::max(0.0, ((y + 0.5) / kFine - 0.5) / kStep);
                const int ix = static_cast<int>(gx), iy = static_cast<int>(gy);
                const float fx = static_cast<float>(gx - ix), fy = static_cast<float>(gy - iy);
                rays_(y, x) = (grid(iy, ix) * (1 - fx) + grid(iy, ix + 1) * fx) * (1 - fy) +
                              (grid(iy + 1, ix) * (1 - fx) + grid(iy + 1, ix + 1) * fx) * fy;
            }
    }

    cv::Mat Take(const BoardSpec& spec, const Place& place, unsigned seed) const {
        int per_square = 1;
        const cv::Mat board = DrawBoard(spec, &per_square);
        const double mm = spec.square_mm / per_square, w = board.cols * mm, h = board.rows * mm;
        const Plane p(place, w, h);
        // ray * t = origin + right * a + down * b
        const cv::Matx33d basis(p.right[0], p.down[0], p.origin[0], p.right[1], p.down[1], p.origin[1], p.right[2],
                                p.down[2], p.origin[2]);
        const cv::Matx33d inverse = basis.inv();
        cv::Mat_<float> sum(m_.height, m_.width, 0.f);
        const double paper = spec.square_mm;   // white margin
        for (int y = 0; y < rays_.rows; ++y)
            for (int x = 0; x < rays_.cols; ++x) {
                const cv::Vec3d q = inverse * cv::Vec3d(rays_(y, x));
                const double a = q[0] / q[2], b = q[1] / q[2];
                float value = 90;
                if (a > -paper && b > -paper && a < w + paper && b < h + paper) {
                    value = 200;
                    if (a >= 0 && b >= 0 && a < w && b < h && board.at<uchar>(static_cast<int>(b / mm), static_cast<int>(a / mm)) < 128)
                        value = 35;
                }
                sum(y / kFine, x / kFine) += value / (kFine * kFine);
            }
        cv::Mat noise(sum.size(), CV_32F), out;
        cv::RNG rng(seed);
        rng.fill(noise, cv::RNG::NORMAL, 0, 3);
        cv::GaussianBlur(sum, sum, {0, 0}, 0.6);
        cv::Mat(sum + noise).convertTo(out, CV_8U);
        return out;
    }

private:
    static constexpr int kFine = 3;
    CameraModel m_;
    cv::Mat_<cv::Vec3f> rays_;
};

struct Outcome { int code; std::string text; };
Outcome Run(const std::string& args) {
    FILE* p = popen((std::string(TURRET_CALIBRATE) + " " + args + " 2>&1").c_str(), "r");
    REQUIRE(p);
    std::string text;
    char buffer[512];
    while (fgets(buffer, sizeof buffer, p)) text += buffer;
    return {WEXITSTATUS(pclose(p)), text};
}

// How far apart two lenses put the same thing, at worst, over the picture. A
// shift of all of it is the same as a slightly different mount, which is solved
// later: it is given separately.
struct Difference { double worst = 0, shift = 0; };
Difference Compare(const CameraModel& a, const CameraModel& b) {
    std::vector<Pixel> all;
    Pixel mean;
    for (int i = 0; i <= 10; ++i)
        for (int j = 0; j <= 10; ++j) {
            const Pixel p{a.width * i / 10.0, a.height * j / 10.0};
            const auto q = b.HeadToPixel(a.PixelToHead(p));
            if (!q) return {1e9, 1e9};
            all.push_back({q->x - p.x, q->y - p.y});
            mean.x += all.back().x / 121;
            mean.y += all.back().y / 121;
        }
    Difference d;
    d.shift = std::hypot(mean.x, mean.y);
    for (const Pixel& p : all) d.worst = std::max(d.worst, std::hypot(p.x - mean.x, p.y - mean.y));
    return d;
}

CameraModel WithLens(CameraModel m, const LensCalibration& l) {
    m.fx = l.fx;
    m.fy = l.fy;
    m.cx = *l.cx;
    m.cy = *l.cy;
    m.distortion = l.distortion;
    return m;
}

}  // namespace

TEST_CASE("board: noisy corners give the lens back, a spoilt picture is left out") {
    const CameraModel truth = Camera();
    const BoardSpec spec;
    for (unsigned seed = 1; seed <= 5; ++seed) {
        std::mt19937 rng(seed);
        std::vector<BoardView> views;
        for (const Place& p : kPlaces) views.push_back(Seen(truth, spec, p, rng, 0.2));
        // The board was moved, or bent, while this one was taken.
        for (size_t i = 0; i < views[5].image.size(); ++i) views[5].image[i].x += (i % 9) * (i % 9) * 0.3f;
        const BoardResult r = CalibrateBoard(&views, {2048, 1088});
        INFO(r.error);
        REQUIRE(r.ok);
        const Difference d = Compare(truth, WithLens(truth, r.lens));
        INFO(seed << ": " << r.error << " fx " << r.lens.fx << " worst " << d.worst << " shift " << d.shift);
        CHECK_FALSE(views[5].used);
        CHECK(std::count_if(views.begin(), views.end(), [](const BoardView& v) { return v.used; }) == 11);
        CHECK(std::abs(r.lens.fx / truth.fx - 1) < 0.003);
        CHECK(r.lens.error_px < 0.4);
        // 3 px are 0.1 degree.
        CHECK(d.worst < 3);
        CHECK(d.shift < 5);
        for (const std::string& w : r.warnings) UNSCOPED_INFO(w);
        CHECK(r.warnings.empty());
    }
}

TEST_CASE("board: poor sets of pictures are refused or warned about") {
    const CameraModel truth = Camera();
    const BoardSpec spec;
    std::mt19937 rng(1);
    const auto calibrate = [&](const std::vector<Place>& places) {
        std::vector<BoardView> views;
        for (const Place& p : places) views.push_back(Seen(truth, spec, p, rng, 0.2));
        return CalibrateBoard(&views, {2048, 1088});
    };
    const BoardResult few = calibrate({kPlaces[0], kPlaces[1], kPlaces[2]});
    CHECK_FALSE(few.ok);
    CHECK_THAT(few.error, ContainsSubstring("only 3 usable pictures"));

    // Always straight ahead, in the middle.
    std::vector<Place> flat;
    for (int i = 0; i < 12; ++i) flat.push_back({i * 2.0 - 12, 0, 600.0 + 5 * i, 1.0 * (i % 3), 0});
    const BoardResult r = calibrate(flat);
    std::string all = r.error;
    for (const std::string& w : r.warnings) all += "\n" + w;
    CHECK_THAT(all, ContainsSubstring("tilt") || ContainsSubstring("makes no sense"));
    if (r.ok) CHECK_THAT(all, ContainsSubstring("upper left"));
}

TEST_CASE("board: the printed board has the right size and pattern") {
    for (bool charuco : {false, true}) {
        BoardSpec spec;
        spec.charuco = charuco;
        spec.square_mm = 24;
        const std::string svg = BoardSvg(spec);
        CHECK_THAT(svg, ContainsSubstring("width=\"264mm\" height=\"192mm\" viewBox=\"0 0 264 192\""));
        // Paint the rectangles, 2 px per mm, and look for the board in that.
        cv::Mat paper(192 * 4, 264 * 4, CV_8U, cv::Scalar(255));
        const std::regex rect("<rect x=\"([0-9.]+)\" y=\"([0-9.]+)\" width=\"([0-9.]+)\" height=\"([0-9.]+)\"/>");
        for (std::sregex_iterator it(svg.begin(), svg.end(), rect), end; it != end; ++it) {
            const auto px = [&](int i) { return static_cast<int>(std::lround(4 * std::stod((*it)[i]))); };
            paper(cv::Rect(px(1), px(2), px(3), px(4))) = 0;
        }
        BoardView v;
        std::string error;
        REQUIRE(FindBoard(paper, spec, &v, &error));
        REQUIRE(v.image.size() == 54);
        for (size_t i = 1; i < v.image.size(); ++i) {
            const double on_paper = cv::norm(v.image[i] - v.image[0]) / 4, wanted = cv::norm(v.object[i] - v.object[0]);
            CHECK(std::abs(on_paper - wanted) < 0.1);
        }
    }
}

TEST_CASE("board: full size pictures, and one of something else") {
    const CameraModel truth = Camera();
    const Photographer camera(truth);
    const BoardSpec spec;
    std::string error;
    std::mt19937 rng(1);
    for (int i : {0, 2, 5}) {
        BoardView v;
        REQUIRE(FindBoard(camera.Take(spec, kPlaces[i], 1), spec, &v, &error));
        const BoardView real = Seen(truth, spec, kPlaces[i], rng, 0);
        REQUIRE(v.image.size() == real.image.size());
        // The board may be found from either end.
        const size_t n = v.image.size();
        const bool turned = cv::norm(v.image[0] - real.image[0]) > 20;
        double sum = 0;
        for (size_t k = 0; k < n; ++k) sum += std::pow(cv::norm(v.image[k] - real.image[turned ? n - 1 - k : k]), 2);
        CHECK(std::sqrt(sum / n) < 0.15);
    }
    // Leaves, gravel: must not keep the user waiting for minutes.
    cv::Mat clutter(1088, 2048, CV_8U);
    cv::RNG(1).fill(clutter, cv::RNG::UNIFORM, 0, 256);
    cv::GaussianBlur(clutter, clutter, {0, 0}, 3);
    cv::normalize(clutter, clutter, 0, 255, cv::NORM_MINMAX);
    BoardView v;
    const auto start = std::chrono::steady_clock::now();
    CHECK_FALSE(FindBoard(clutter, spec, &v, &error));
    CHECK_THAT(error, ContainsSubstring("9x6 inner corners"));
    CHECK(std::chrono::steady_clock::now() - start < std::chrono::seconds(20));
}

TEST_CASE("turret_calibrate: from pictures to the file, crosshair and tilt stay") {
    TempDir dir;
    // Half the size, to save time.
    const CameraModel truth = Camera(0.5);
    const Photographer camera(truth);
    StoredCalibration before;
    before.serial = "123";
    before.width = truth.width;
    before.height = truth.height;
    before.mount = MountCalibration{0.5, -0.5, 1.25, "2026-12-01"};
    before.crosshair = Pixel{530, 260};
    before.lens = LensCalibration{};
    before.lens->fx = before.lens->fy = 700;
    before.lens->source = "motion";
    std::string error;
    const std::string path = CalibrationPath(dir.File("out"), "123");
    REQUIRE(SaveCalibration(path, before, &error));

    for (bool charuco : {false, true}) {
        BoardSpec spec;
        spec.charuco = charuco;
        std::string images;
        for (size_t i = 0; i < 9; ++i) {
            const std::string name = dir.File("view" + std::to_string(i) + ".png");
            Place place = kPlaces[i];
            if (charuco) { place.x *= 1.35; place.y *= 1.5; }   // partly outside
            cv::imwrite(name, camera.Take(spec, place, static_cast<unsigned>(i)));
            images += " " + name;
        }
        const Outcome r = Run(std::string("--board 9x6 --square 25 --serial 123 --sensor 1024x544 --out ") + dir.File("out") +
                              (charuco ? " --charuco" : "") + images);
        INFO(r.text);
        REQUIRE(r.code == 0);
        std::vector<std::string> problems;
        const StoredCalibration c = LoadCalibration(path, &problems);
        CHECK(problems.empty());
        REQUIRE(c.lens);
        CHECK(c.lens->source == "board");
        CHECK(std::abs(c.lens->fx / truth.fx - 1) < 0.004);
        CHECK(Compare(truth, WithLens(truth, *c.lens)).worst < 3);
        CHECK(Compare(truth, WithLens(truth, *c.lens)).shift < 3);
        CHECK(c.lens->error_px < 0.3);
        REQUIRE(c.mount);
        CHECK(c.mount->roll == 1.25);
        REQUIRE(c.crosshair);
        CHECK(c.crosshair->x == 530);

        if (!charuco) {
            // Pictures of a part of the sensor need to say which part.
            const Outcome wrong = Run("--serial 123 --out " + dir.File("out") + images);
            CHECK(wrong.code == 1);
            CHECK_THAT(wrong.text, ContainsSubstring("full preset"));
            const Outcome shifted = Run("--serial 9 --out " + dir.File("out") + " --offset-x 512 --offset-y 272" + images);
            INFO(shifted.text);
            std::vector<std::string> p;
            const StoredCalibration s = LoadCalibration(CalibrationPath(dir.File("out"), "9"), &p);
            REQUIRE(s.lens);
            CHECK(std::abs(*s.lens->cx - *c.lens->cx - 512) < 3);
            CHECK(std::abs(*s.lens->cy - *c.lens->cy - 272) < 3);
        }
    }
}

TEST_CASE("turret_calibrate: wrong use") {
    TempDir dir;
    CHECK(Run("").code == 2);
    CHECK(Run("--board 9by6 x.png").code == 1);
    CHECK(Run("--out " + dir.File("out") + " x.png").code == 1);
    const Outcome r = Run(dir.File("missing.png"));
    CHECK(r.code == 1);
    CHECK_THAT(r.text, ContainsSubstring("cannot be read"));
    CHECK(Run("--print " + dir.File("b.svg")).code == 0);
    CHECK(fs::file_size(dir.File("b.svg")) > 1000);
    CHECK(Run("--print /proc/nowhere/b.svg").code == 1);
}
