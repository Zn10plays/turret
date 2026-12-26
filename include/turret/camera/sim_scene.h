#pragma once
// What the simulated camera looks at: sky, ground, a few fixed things and
// balloons, all at fixed directions as seen from the turret. The picture
// depends on where the gimbal points, so tracking and calibration can be tried
// without hardware.

#include <cstdint>
#include <vector>

#include "turret/calib/camera_model.h"
#include "turret/camera/camera.h"

namespace turret::camera {

class SimScene {
public:
    // Sizes and positions in rev. Levels are 0..255 at normal exposure.
    struct Balloon {
        Angles centre;
        double radius = 0.003;
        double level = 40;
        Angles swing{};              // moves to and fro by this much
        double period = 20;          // s
        double breathe = 0;          // radius changes by this fraction: near and far

        Angles At(double seconds) const;
        double RadiusAt(double seconds) const;
    };
    struct Board {
        Angles centre;
        double width = 0.01, height = 0.01;
        double level = 100;
        double level2 = -1;          // chequered with this one; < 0 = plain
        bool front = false;          // hides the balloons
    };

    explicit SimScene(const CameraModel& lens);   // empty: only sky and ground
    // The one turretd shows with simulated cameras.
    static SimScene Default(const CameraModel& lens);
    // An 8 mm lens on the acA2000-165um, with some distortion, mounted slightly tilted.
    static CameraModel DefaultLens();

    // 8 bit gray, roi.width bytes per row. Thread-safe.
    void Paint(uint8_t* out, const Roi& roi, Angles gimbal, double seconds, double light = 1) const;

    std::vector<Balloon> balloons;
    std::vector<Board> boards;
    double sky = 150, ground = 75;

private:
    void PaintBalloon(uint8_t* out, const Roi& roi, Angles gimbal, const Balloon& b, double seconds, double light) const;
    void PaintBoard(uint8_t* out, const Roi& roi, Angles gimbal, const Board& b, double light) const;

    const CameraModel lens_;
    std::vector<uint8_t> noise_;     // 0..7
};

}  // namespace turret::camera
