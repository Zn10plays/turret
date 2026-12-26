#pragma once
// Calibration without a checkerboard: one still object, seen in many places of
// the picture while the gimbal turns by known angles.
//
// What such data can tell:
// - focal length and roll: always, once the object moved across the picture.
// - mount yaw and pitch: at first glance they look just like another direction
//   of the object; only the way the picture turns at the far ends of the
//   movement tells them apart. With an 8 mm lens: to 0.1 degree over the full
//   sensor, to about 1 degree over 640x480 (less if the object is at the height
//   of the axes). A wrong zero of the pitch encoder looks exactly like mount
//   pitch, and is corrected by it.
// - principal point and k1: only if the object was seen well outside the middle
//   640x480. Otherwise they stay in the middle, and 0.
// - fy apart from fx, other distortion: not solved, pixels are square.
// - the distance of the camera from the axes: turning also moves the camera, so
//   the picture of an object at distance D moves as if the focal length were
//   longer by offset/D: 10 cm at 3 m is 3 %. The two cannot be told apart, so
//   the object must be far away.
// Uncertain parameters are held near their usual value (a prior), so they only
// move as far as the data really says.
//
// The zero of yaw doesn't matter, not even a wrong 1/8 rev after a power cycle.
// Pitch does: it must be the angle to the yaw axis within a few degrees, and
// being 1/10 rev off spoils the result. So the position must be confirmed.

#include <string>
#include <vector>

#include "turret/calib/camera_model.h"
#include "turret/core/pose_history.h"

namespace turret {

struct MotionSample {
    Pose gimbal;
    Pixel pixel;
};

struct MotionFit {
    bool ok = false;
    std::string error;          // for the operator
    CameraModel model;
    double rms_px = 0;          // without the outliers
    double focal_sd = 0;        // standard deviation, share of the focal length
    double roll_sd = 0;         // degrees
    int used = 0, outliers = 0;
    bool edges_solved = false;  // the result is good up to the edges of the sensor
};

// `start` gives the sensor size and the values of what isn't solved. With
// `keep_lens` (from a checkerboard) only the mount is solved.
// Takes up to a second: not for the web or tracker thread.
MotionFit SolveMotion(const std::vector<MotionSample>& samples, const CameraModel& start, bool keep_lens);

}  // namespace turret
