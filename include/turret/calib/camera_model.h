#pragma once
// Pixels <-> directions, for one camera that sits on the moving head.
//
// Pixels are always full sensor pixels: add the ROI offset to a position in a
// cropped image. Images are never undistorted, only single points are.
//
// Frames: x right, y down, z forward. The head is turned by pitch, then yaw:
//   world = Ry(yaw) * Rx(pitch) * mount * camera ray
// "World" is fixed to the base of the turret, so a still object has the same
// WorldDirection however the gimbal moves. That is what a tracker filters.
//
// The distance between the camera and the axes or the launcher is ignored: it
// only matters for near objects (10 cm offset: 1.1 degrees at 5 m).

#include <array>
#include <optional>
#include <string>

#include "turret/core/state.h"

namespace turret {

struct Angles { double yaw = 0, pitch = 0; };   // rev; right / up positive
struct Pixel { double x = 0, y = 0; };
using Vec3 = std::array<double, 3>;

struct CameraModel {
    int width = 0, height = 0;                  // full sensor
    double fx = 0, fy = 0, cx = 0, cy = 0;      // pixels
    std::array<double, 5> distortion{};         // k1 k2 p1 p2 k3, as in OpenCV
    // How the camera is tilted on the head, degrees: right, up, clockwise as
    // seen from behind it.
    double mount_yaw = 0, mount_pitch = 0, mount_roll = 0;
    bool mount_known = false;
    Pixel crosshair;                            // where the launcher points
    std::string source = "guess";               // see CameraGeometry
    double error_px = 0;

    // Good enough to start with: ideal lens, centred, no tilt.
    static CameraModel FromLens(int width, int height, double lens_mm, double pixel_um);

    // Unit vector in the head frame, and back. No pixel if it is behind the
    // camera or so far outside the picture that the lens model breaks down.
    Vec3 PixelToHead(Pixel p) const;
    std::optional<Pixel> HeadToPixel(const Vec3& v) const;

    // Direction of what is seen at `p` while the gimbal is at `gimbal`.
    Angles WorldDirection(Pixel p, Angles gimbal) const;
    // Where something in direction `world` appears.
    std::optional<Pixel> Project(Angles world, Angles gimbal) const;
    // Where the gimbal must point to have `world` under the crosshair. Not
    // limited to the travel range.
    Angles AimAt(Angles world) const;
};

// Whether every pixel of the sensor has a direction that leads back to it. Not
// so for swapped or mistyped distortion numbers.
bool LensIsUsable(const CameraModel& m);

CameraGeometry ToGeometry(const std::string& camera, const CameraModel& m);

}  // namespace turret
