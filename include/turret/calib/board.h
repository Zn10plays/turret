#pragma once
// Lens calibration from pictures of a printed checkerboard or ChArUco board.
// Used by apps/turret_calibrate; turretd doesn't need it (nor calib3d).

#include <opencv2/core.hpp>
#include <string>
#include <vector>

#include "turret/calib/calibration_file.h"

namespace turret {

struct BoardSpec {
    int columns = 9, rows = 6;   // inner corners; one square more each way
    double square_mm = 25;
    bool charuco = false;        // with markers: may be partly outside the picture
};

struct BoardView {
    std::string name;
    std::vector<cv::Point3f> object;   // mm on the board
    std::vector<cv::Point2f> image;    // full sensor pixels
    double error_px = 0;               // rms, from CalibrateBoard
    double tilt_deg = 0;               // of the board against the picture
    bool used = false;
};

// Finds the corners, sub-pixel. Positions are those in `gray`.
bool FindBoard(const cv::Mat& gray, const BoardSpec& spec, BoardView* view, std::string* error);

struct BoardResult {
    bool ok = false;
    std::string error;
    LensCalibration lens;
    double focal_sd_px = 0;
    std::vector<std::string> warnings;   // what would make it better
};

// Views that don't fit the others are left out (used = false).
BoardResult CalibrateBoard(std::vector<BoardView>* views, cv::Size sensor);

// The board in its smallest form: black 0, white 255, `per_square` pixels each.
cv::Mat DrawBoard(const BoardSpec& spec, int* per_square);
// For printing at 100 %.
std::string BoardSvg(const BoardSpec& spec);

}  // namespace turret
