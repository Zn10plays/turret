// Lens calibration from pictures of a printed board, taken with the page's
// snapshot button using the full sensor preset.
//
//   turret_calibrate --print board.svg                       a board to print
//   turret_calibrate --serial 21720592 --out DIR *.png       calibrate and save

#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include <string>
#include <vector>

#include "turret/calib/board.h"

using namespace turret;

namespace {

int Usage(int code) {
    (code ? std::cerr : std::cout) <<
        "usage: turret_calibrate [options] IMAGE...       calibrate the lens\n"
        "       turret_calibrate [options] --print FILE   write a board to print (SVG)\n"
        "  --board 9x6        inner corners of the board (one less than squares)\n"
        "  --square 25        size of a square in mm, measured on the paper\n"
        "  --charuco          board with markers; may be partly outside the picture\n"
        "  --serial N         serial number of the camera\n"
        "  --out DIR          save as DIR/N.yaml, keeping crosshair and tilt; for the\n"
        "                     service: /var/lib/turret/calibration (needs sudo)\n"
        "  --sensor 2048x1088 full size of the sensor\n"
        "  --offset-x X --offset-y Y   the images show only a part of the sensor,\n"
        "                     starting here\n"
        "Without --out the result is only shown.\n";
    return code;
}

bool ParseSize(const std::string& s, int min, int max, int* a, int* b) {
    char rest;
    return std::sscanf(s.c_str(), "%dx%d%c", a, b, &rest) == 2 && *a >= min && *b >= min && *a <= max && *b <= max;
}

bool ParseNumber(const std::string& s, double min, double max, double* v) {
    char* end = nullptr;
    *v = std::strtod(s.c_str(), &end);
    return !s.empty() && *end == '\0' && *v >= min && *v <= max;
}

int Fail(const std::string& text) {
    std::cerr << "turret_calibrate: " << text << "\n";
    return 1;
}

}  // namespace

int main(int argc, char** argv) {
    BoardSpec spec;
    std::string serial, out, print;
    int sensor_w = 2048, sensor_h = 1088;
    double offset_x = 0, offset_y = 0;
    bool offset = false;
    std::vector<std::string> images;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--help" || a == "-h") return Usage(0);
        if (a == "--charuco") { spec.charuco = true; continue; }
        if (a.rfind("--", 0) != 0) { images.push_back(a); continue; }
        if (i + 1 >= argc) return Usage(2);
        const std::string v = argv[++i];
        bool ok = true;
        if (a == "--board") ok = ParseSize(v, 3, 20, &spec.columns, &spec.rows);
        else if (a == "--square") ok = ParseNumber(v, 1, 1000, &spec.square_mm);
        else if (a == "--serial") ok = !(serial = v).empty();
        else if (a == "--out") ok = !(out = v).empty();
        else if (a == "--print") ok = !(print = v).empty();
        else if (a == "--sensor") ok = ParseSize(v, 100, 20000, &sensor_w, &sensor_h);
        else if (a == "--offset-x") ok = offset = ParseNumber(v, 0, 20000, &offset_x);
        else if (a == "--offset-y") ok = offset = ParseNumber(v, 0, 20000, &offset_y);
        else return Usage(2);
        if (!ok) return Fail("'" + v + "' is not a valid value for " + a);
    }
    if (!print.empty()) {
        std::ofstream f(print);
        f << BoardSvg(spec);
        f.close();
        if (!f) return Fail("cannot write " + print);
        std::cout << "wrote " << print << ". Print it at 100 %, measure a square and pass its size with --square.\n";
        return 0;
    }
    if (images.empty()) return Usage(2);
    if (!out.empty() && serial.empty()) return Fail("--out needs --serial, the file is named after it");

    std::vector<BoardView> views;
    for (const std::string& name : images) {
        std::printf("%s: ", name.c_str());
        std::fflush(stdout);
        const cv::Mat image = cv::imread(name, cv::IMREAD_GRAYSCALE);
        if (image.empty()) { std::printf("cannot be read, skipped\n"); continue; }
        const bool full = image.cols == sensor_w && image.rows == sensor_h;
        if (full ? offset_x > 0 || offset_y > 0
                 : !offset || offset_x + image.cols > sensor_w || offset_y + image.rows > sensor_h) {
            std::printf("\n");
            return Fail("the image is " + std::to_string(image.cols) + "x" + std::to_string(image.rows) + ", the sensor " +
                        std::to_string(sensor_w) + "x" + std::to_string(sensor_h) +
                        (offset ? ": that doesn't fit the given offset"
                                : ". Take the pictures with the full preset, or give --offset-x and --offset-y"));
        }
        BoardView v;
        v.name = name;
        std::string error;
        if (!FindBoard(image, spec, &v, &error)) { std::printf("%s, skipped\n", error.c_str()); continue; }
        std::printf("%zu corners\n", v.image.size());
        for (cv::Point2f& p : v.image) p += cv::Point2f(static_cast<float>(offset_x), static_cast<float>(offset_y));
        views.push_back(std::move(v));
    }

    const BoardResult r = CalibrateBoard(&views, {sensor_w, sensor_h});
    if (!views.empty()) std::printf("\n%8s %8s\n", "error px", "tilt");
    for (const BoardView& v : views)
        std::printf("%8.2f %7.0f°  %s%s\n", v.error_px, v.tilt_deg, v.name.c_str(), v.used ? "" : "  (left out)");
    if (!r.ok) return Fail(r.error);
    const LensCalibration& l = r.lens;
    std::printf("\nfocal length  fx %.1f  fy %.1f px  (+-%.1f)\ncentre        cx %.1f  cy %.1f px\n"
                "distortion    k1 %.4f  k2 %.4f  p1 %.5f  p2 %.5f\nerror         %.2f px\n",
                l.fx, l.fy, 2 * r.focal_sd_px, *l.cx, *l.cy, l.distortion[0], l.distortion[1], l.distortion[2],
                l.distortion[3], l.error_px);
    for (const std::string& w : r.warnings) std::printf("warning: %s\n", w.c_str());
    if (out.empty()) {
        std::printf("not saved; add --serial and --out\n");
        return 0;
    }

    const std::string path = CalibrationPath(out, serial);
    std::vector<std::string> problems;
    StoredCalibration c = LoadCalibration(path, &problems);
    for (const std::string& p : problems) std::printf("warning: %s: %s\n", path.c_str(), p.c_str());
    if (!problems.empty()) std::printf("the old file is kept as %s.bad\n", path.c_str());
    if (!c.serial.empty() && c.serial != serial) return Fail(path + " is for camera " + c.serial);
    if (c.width > 0 && (c.width != sensor_w || c.height != sensor_h)) c.crosshair.reset();
    c.serial = serial;
    c.width = sensor_w;
    c.height = sensor_h;
    c.lens = l;
    std::string error;
    if (!SaveCalibration(path, c, &error)) return Fail(error);
    std::printf("saved to %s\n", path.c_str());
    if (!c.mount) std::printf("next: calibration by motion on the page, for the tilt of the camera on the head\n");
    return 0;
}
