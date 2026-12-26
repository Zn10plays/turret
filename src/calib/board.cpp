#include "turret/calib/board.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <opencv2/aruco/charuco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace turret {
namespace {

constexpr size_t kMinViews = 5, kGoodViews = 10;
constexpr size_t kMinCorners = 8;            // of a partly visible board
constexpr double kMinSpacingPx = 10;
constexpr double kBadViewPx = 0.5, kBadViewFactor = 2.5;   // both must be exceeded
constexpr double kMaxErrorPx = 2, kGoodErrorPx = 0.7;

constexpr int kMarkerModules = 6, kSquareModules = 8;      // 4x4 markers with their black border

cv::Ptr<cv::aruco::CharucoBoard> MakeCharuco(const BoardSpec& s) {
    return cv::aruco::CharucoBoard::create(
        s.columns + 1, s.rows + 1, static_cast<float>(s.square_mm),
        static_cast<float>(s.square_mm * kMarkerModules / kSquareModules),
        cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_250));
}

double Rms(const std::vector<double>& v) {
    double sum = 0;
    for (double x : v) sum += x * x;
    return v.empty() ? 0 : std::sqrt(sum / v.size());
}

std::string Format(const char* format, double a, double b = 0) {
    char text[300];
    std::snprintf(text, sizeof text, format, a, b);
    return text;
}

// To a few pixels. Large pictures are searched at half size: a board that is too
// small then is too far away to be of use, and a picture full of detail without
// a board would take minutes.
bool FindCheckerboard(const cv::Mat& gray, cv::Size corners, std::vector<cv::Point2f>* found) {
    const int flags = cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_FAST_CHECK;
    if (gray.cols <= 1200) return cv::findChessboardCorners(gray, corners, *found, flags);
    cv::Mat half;
    cv::resize(gray, half, {gray.cols / 2, gray.rows / 2}, 0, 0, cv::INTER_AREA);
    if (!cv::findChessboardCorners(half, corners, *found, flags)) return false;
    for (cv::Point2f& p : *found) p = {p.x * 2 + 0.5f, p.y * 2 + 0.5f};
    return true;
}

// Distance to the nearest other corner.
double Spacing(const std::vector<cv::Point2f>& p) {
    double best = 1e9;
    for (size_t i = 0; i < p.size(); ++i)
        for (size_t j = 0; j < i; ++j) best = std::min(best, cv::norm(p[i] - p[j]));
    return best;
}

void CheckCoverage(const std::vector<BoardView>& views, cv::Size sensor, std::vector<std::string>* warnings) {
    static constexpr const char* kPlaces[3][3] = {{"upper left", "top", "upper right"},
                                                  {"left", "middle", "right"},
                                                  {"lower left", "bottom", "lower right"}};
    int count[3][3] = {};
    size_t tilted = 0;
    for (const BoardView& v : views) {
        if (!v.used) continue;
        tilted += v.tilt_deg > 15;
        for (const cv::Point2f& p : v.image) {
            // The outer fields are a quarter of the picture wide.
            const auto field = [](double x, double size) { return x < size / 4 ? 0 : x < size * 3 / 4 ? 1 : 2; };
            ++count[field(p.y, sensor.height)][field(p.x, sensor.width)];
        }
    }
    std::string empty;
    for (int y = 0; y < 3; ++y)
        for (int x = 0; x < 3; ++x)
            if (count[y][x] < 5) empty += (empty.empty() ? "" : ", ") + std::string(kPlaces[y][x]);
    if (!empty.empty()) warnings->push_back("the board was hardly seen in these parts of the picture: " + empty);
    if (tilted < 3)
        warnings->push_back("tilt the board more (20 to 45 degrees, different ways): only that shows the focal length");
}

}  // namespace

bool FindBoard(const cv::Mat& gray, const BoardSpec& spec, BoardView* view, std::string* error) {
    view->object.clear();
    view->image.clear();
    if (spec.charuco) {
        const auto board = MakeCharuco(spec);
        std::vector<int> marker_ids, ids;
        std::vector<std::vector<cv::Point2f>> markers;
        cv::aruco::detectMarkers(gray, board->dictionary, markers, marker_ids);
        if (!marker_ids.empty()) cv::aruco::interpolateCornersCharuco(markers, marker_ids, gray, board, view->image, ids);
        for (int id : ids) view->object.push_back(board->chessboardCorners[id]);
        if (view->image.size() < kMinCorners) {
            *error = "no board found (only " + std::to_string(view->image.size()) + " corners)";
            return false;
        }
    } else {
        if (!FindCheckerboard(gray, {spec.columns, spec.rows}, &view->image)) {
            *error = "no board with " + std::to_string(spec.columns) + "x" + std::to_string(spec.rows) +
                     " inner corners found; all of it must be visible, and near";
            view->image.clear();
            return false;
        }
        for (int y = 0; y < spec.rows; ++y)
            for (int x = 0; x < spec.columns; ++x)
                view->object.emplace_back(static_cast<float>(x * spec.square_mm), static_cast<float>(y * spec.square_mm), 0.f);
    }
    const double spacing = Spacing(view->image);
    if (spacing < kMinSpacingPx) {
        *error = "the board is too small in the picture";
        return false;
    }
    // With markers it is done already, with a window that leaves them out.
    if (!spec.charuco) {
        // The window must not reach the next corner.
        const int half = std::clamp(static_cast<int>(spacing * 0.35), 3, 11);
        cv::cornerSubPix(gray, view->image, {half, half}, {-1, -1},
                         {cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 40, 0.005});
    }
    return true;
}

BoardResult CalibrateBoard(std::vector<BoardView>* views, cv::Size sensor) {
    BoardResult r;
    for (BoardView& v : *views) v.used = v.image.size() >= kMinCorners && v.image.size() == v.object.size();
    cv::Mat k, d, sd_intrinsic, sd_extrinsic, per_view;
    std::vector<cv::Mat> rvecs, tvecs;
    std::vector<double> errors;
    while (true) {
        std::vector<std::vector<cv::Point3f>> object;
        std::vector<std::vector<cv::Point2f>> image;
        std::vector<BoardView*> used;
        for (BoardView& v : *views) {
            if (!v.used) continue;
            object.push_back(v.object);
            image.push_back(v.image);
            used.push_back(&v);
        }
        if (used.size() < kMinViews) {
            r.error = "only " + std::to_string(used.size()) + " usable pictures, at least " + std::to_string(kMinViews) +
                      " are needed (better " + std::to_string(kGoodViews) + " to 20)";
            return r;
        }
        try {
            // k3 only follows the noise with a lens of this kind.
            cv::calibrateCamera(object, image, sensor, k, d, rvecs, tvecs, sd_intrinsic, sd_extrinsic, per_view,
                                cv::CALIB_FIX_K3);
        } catch (const cv::Exception& e) {
            r.error = std::string("no solution: ") + e.what();
            return r;
        }
        errors.clear();
        for (size_t i = 0; i < used.size(); ++i) {
            errors.push_back(per_view.at<double>(static_cast<int>(i)));
            used[i]->error_px = errors.back();
            cv::Mat rotation;
            cv::Rodrigues(rvecs[i], rotation);
            used[i]->tilt_deg = std::acos(std::min(1.0, std::abs(rotation.at<double>(2, 2)))) * 180 / CV_PI;
        }
        std::vector<double> sorted = errors;
        std::sort(sorted.begin(), sorted.end());
        const size_t worst = std::max_element(errors.begin(), errors.end()) - errors.begin();
        if (errors[worst] <= std::max(kBadViewPx, kBadViewFactor * sorted[sorted.size() / 2])) break;
        used[worst]->used = false;   // and once more without it
    }

    LensCalibration& l = r.lens;
    l.fx = k.at<double>(0, 0);
    l.fy = k.at<double>(1, 1);
    l.cx = k.at<double>(0, 2);
    l.cy = k.at<double>(1, 2);
    for (int i = 0; i < 5; ++i) l.distortion[i] = d.at<double>(i);
    l.source = "board";
    l.error_px = Rms(errors);
    l.date = Today();
    r.focal_sd_px = sd_intrinsic.at<double>(0);

    if (!(l.error_px < kMaxErrorPx)) {
        r.error = Format("the pictures don't fit together (error %.1f px): is the board flat, its size right, and "
                         "the lens in focus?", l.error_px);
        return r;
    }
    StoredCalibration check;
    check.lens = l;
    std::vector<std::string> problems;
    ApplyCalibration(CameraModel::FromLens(sensor.width, sensor.height, 8, 5.5), check, &problems);
    if (!problems.empty()) {
        r.error = "the result makes no sense for the whole picture; take pictures with the board in its corners too";
        return r;
    }
    if (l.error_px > kGoodErrorPx) r.warnings.push_back(Format("the error of %.2f px is high; 0.1 to 0.5 is usual", l.error_px));
    if (errors.size() < kGoodViews) r.warnings.push_back("few pictures; 10 to 20 give a better result");
    if (r.focal_sd_px > 0.003 * l.fx)
        r.warnings.push_back(Format("the focal length is uncertain (+-%.0f px); add pictures with a tilted board", 2 * r.focal_sd_px));
    if (std::abs(l.fx / l.fy - 1) > 0.01) r.warnings.push_back("fx and fy differ by more than 1 %; they should be nearly equal");
    CheckCoverage(*views, sensor, &r.warnings);
    r.ok = true;
    return r;
}

cv::Mat DrawBoard(const BoardSpec& spec, int* per_square) {
    cv::Mat board;
    if (spec.charuco) {
        *per_square = kSquareModules;
        MakeCharuco(spec)->draw({(spec.columns + 1) * kSquareModules, (spec.rows + 1) * kSquareModules}, board, 0, 1);
        return board;
    }
    *per_square = 1;
    board.create(spec.rows + 1, spec.columns + 1, CV_8U);
    for (int y = 0; y < board.rows; ++y)
        for (int x = 0; x < board.cols; ++x) board.at<uchar>(y, x) = (x + y) % 2 ? 255 : 0;
    return board;
}

std::string BoardSvg(const BoardSpec& spec) {
    int per_square = 1;
    const cv::Mat board = DrawBoard(spec, &per_square);
    const double mm = spec.square_mm / per_square, margin = spec.square_mm / 2, text = 4;
    const double w = board.cols * mm + 2 * margin, h = board.rows * mm + 2 * margin;
    char line[400];
    std::snprintf(line, sizeof line,
                  "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"%gmm\" height=\"%gmm\" viewBox=\"0 0 %g %g\">\n"
                  "<rect width=\"%g\" height=\"%g\" fill=\"white\"/>\n<g fill=\"black\" shape-rendering=\"crispEdges\">\n",
                  w, h, w, h, w, h);
    std::string svg = line;
    for (int y = 0; y < board.rows; ++y)
        for (int x = 0; x < board.cols; ++x) {
            const int first = x;
            while (x < board.cols && board.at<uchar>(y, x) < 128) ++x;
            if (x == first) continue;
            std::snprintf(line, sizeof line, "<rect x=\"%g\" y=\"%g\" width=\"%g\" height=\"%g\"/>\n", margin + first * mm,
                          margin + y * mm, (x - first) * mm, mm);
            svg += line;
        }
    std::snprintf(line, sizeof line,
                  "</g>\n<text x=\"%g\" y=\"%g\" font-size=\"%g\" font-family=\"sans-serif\">%s %dx%d, squares of %g mm. "
                  "Print at 100 %%, measure a square, fix it to something flat.</text>\n</svg>\n",
                  margin, h - margin / 2 + text / 2, text, spec.charuco ? "ChArUco" : "Checkerboard", spec.columns,
                  spec.rows, spec.square_mm);
    return svg + line;
}

}  // namespace turret
