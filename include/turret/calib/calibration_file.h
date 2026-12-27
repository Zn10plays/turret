#pragma once
// What is known about one camera, as a YAML file named after its serial
// number. Written by turretd and turret_calibrate, or by hand:
//
//   serial: "21720592"
//   upside_down: true                       # mounted so (left out if not): all
//                                           #   positions are those in the picture
//                                           #   after turning it upright
//   sensor: {width: 2048, height: 1088}     # full sensor
//   lens:                                   # full sensor pixels
//     fx: 1455                              # only fx is needed:
//     fy: 1455                              #   as fx
//     cx: 1023.5                            #   the middle
//     cy: 543.5
//     distortion: [-0.12, 0.08, 0, 0, 0]    #   k1 k2 p1 p2 k3, as in OpenCV and
//     source: board                         #   Kalibr (radtan); short lists get zeros
//     error_px: 0.2
//     date: 2026-12-26
//   mount: {yaw: 0, pitch: 0, roll: 0.8}    # degrees, see camera_model.h
//   crosshair: {x: 1040, y: 512}            # where the launcher points
//
// Every part may be missing. A part with a mistake is left out and reported,
// the rest is used.

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "turret/calib/camera_model.h"

namespace turret {

struct LensCalibration {
    double fx = 0, fy = 0;
    std::optional<double> cx, cy;        // none = the middle of the sensor
    std::array<double, 5> distortion{};
    std::string source = "board";        // board (or any other tool) / motion
    double error_px = 0;                 // 0 = unknown
    std::string date;
};

struct MountCalibration {
    double yaw = 0, pitch = 0, roll = 0;   // degrees
    std::string date;
};

struct StoredCalibration {
    std::string serial;
    bool upside_down = false;
    int width = 0, height = 0;             // 0 = not given
    std::optional<LensCalibration> lens;
    std::optional<MountCalibration> mount;
    std::optional<Pixel> crosshair;
};

// Empty if `dir` or `serial` is empty.
std::string CalibrationPath(const std::string& dir, const std::string& serial);

// Never throws. A missing file is an empty calibration without problems.
StoredCalibration LoadCalibration(const std::string& path, std::vector<std::string>* problems);

// Replaces the file in one step, so a power cut leaves the old or the new one.
// A file with mistakes in it is kept as <path>.bad.
bool SaveCalibration(const std::string& path, const StoredCalibration& c, std::string* error);

// `start` (lens or guess, for the size of this camera's sensor) with everything
// that is known put in. What doesn't fit this camera is left out and reported.
CameraModel ApplyCalibration(CameraModel start, const StoredCalibration& c, std::vector<std::string>* problems);

// The same calibration for pictures turned by 180 degrees. width, height: of the
// sensor, in case the calibration doesn't say.
void TurnCalibration(StoredCalibration* c, int width, int height);

std::string Today();   // 2026-12-26

}  // namespace turret
