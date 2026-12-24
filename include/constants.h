#pragma once

#ifndef TURRET_SOURCE_DIR
#define TURRET_SOURCE_DIR "."  // normally set by CMake to the project folder
#endif
// Central place for every tunable / wiring constant in the turret gimbal.

namespace Constants {

    // ---------------------------------------------------------------
    // Main camera (PWM driven). UT header: GND / PWM / DIR(always low)
    // ---------------------------------------------------------------
    namespace Trigger {
        inline constexpr int TRIGGER_GPIO_PIN = 13; // RPI 33
        inline constexpr int DIR_GPIO_PIN = 2;      // RPI 32 SHOULD ALWAYS BE LOW

        inline constexpr int DEFAULT_FREQ_HZ = 15000;
        inline constexpr float MAX_DUTY = 0.80f;
        inline constexpr float MIN_DUTY = 0.55f;
    }

    namespace Mag {
        inline constexpr int RELOAD_GPIO_PIN = 3;
    }

    // ---------------------------------------------------------------
    // Gimbal (mjbots r4.11 on pi3hat CAN-FD ports)
    // ---------------------------------------------------------------
    namespace Gimbal {
        // CAN ID of each moteus and the pi3hat CAN-FD port (JC1..JC5 = 1..5)
        // it is plugged into.
        inline constexpr int YAW_MOTOR_ID = 2;
        inline constexpr int YAW_CAN_BUS = 1;
        inline constexpr int PITCH_MOTOR_ID = 1;
        inline constexpr int PITCH_CAN_BUS = 3;

        // +1 / -1 so that "stick right" = yaw right and "stick up" = pitch up.
        inline constexpr double YAW_DIRECTION = 1.0;
        inline constexpr double PITCH_DIRECTION = 1.0;

        // Travel limits in output revolutions. Test bed: +-0.5 rev max.
        inline constexpr double YAW_MIN_REV = -0.5;
        inline constexpr double YAW_MAX_REV = 0.5;
        inline constexpr double PITCH_MIN_REV = -0.5;
        inline constexpr double PITCH_MAX_REV = 0.5;

        // true  -> limits are relative to where the gimbal is at start-up
        //          (start-up pose becomes 0).
        // false -> limits are on the raw moteus position.
        inline constexpr bool LIMITS_RELATIVE_TO_STARTUP = false;

        // If the measured position goes this far past a limit, the motors
        // are stopped (safety trip). In revolutions.
        inline constexpr double LIMIT_TRIP_MARGIN_REV = 0.03;

        // --- Motion limits (enforced by the gimbal, whatever the source) ---
        // Per axis. Yaw is a QDD with an 8:1 reducer and can run much
        // faster than pitch.
        //
        // MAX_SPEED:   hard cap for any velocity command, rev/s.
        // ACCEL_LIMIT: rev/s^2. moteus ramps velocity at this rate (this is
        //              what makes motion smooth); the soft limits also use
        //              it to brake early enough to stop before the limit.
        // GOTO_SPEED:  speed for "go to" moves such as Home, rev/s.
        inline constexpr double YAW_MAX_SPEED_REV_S = 1.0;
        inline constexpr double YAW_ACCEL_LIMIT_REV_S2 = 4.0;
        inline constexpr double YAW_GOTO_SPEED_REV_S = 0.5;

        inline constexpr double PITCH_MAX_SPEED_REV_S = 0.4;
        inline constexpr double PITCH_ACCEL_LIMIT_REV_S2 = 1.5;
        inline constexpr double PITCH_GOTO_SPEED_REV_S = 0.2;

        // Extra distance kept clear of each travel limit when braking, rev.
        inline constexpr double SOFT_LIMIT_MARGIN_REV = 0.01;
        // Once the velocity command is 0 and the axis has slowed below this,
        // the current position is latched and held, rev/s.
        inline constexpr double HOLD_ENTRY_SPEED_REV_S = 0.02;

        inline constexpr double MAX_TORQUE_NM = 1.0;
        // moteus stops itself if it hears nothing for this long.
        inline constexpr double WATCHDOG_TIMEOUT_S = 0.1;

        inline constexpr double CONTROL_RATE_HZ = 200.0;
    }

    // ---------------------------------------------------------------
    // PS4 teleop: stick -> velocity. See docs/gimbal.md.
    //   left stick  Y -> pitch      right stick X -> yaw
    //   velocity = GAIN * expo(stick), then capped to MAX_SPEED (both here
    //   and again by the gimbal's MAX_SPEED_REV_S).
    // ---------------------------------------------------------------
    namespace Teleop {
        inline constexpr double YAW_GAIN_REV_S = 1.0;     // full stick -> rev/s
        inline constexpr double PITCH_GAIN_REV_S = 0.35;
        inline constexpr double YAW_MAX_REV_S = 1.0;      // teleop speed cap
        inline constexpr double PITCH_MAX_REV_S = 0.35;
        // Ignore stick movement smaller than this (0..1). Output is rescaled
        // so there is no jump at the edge of the deadzone.
        inline constexpr double DEADZONE = 0.08;
        // 0 = linear, 1 = fully cubic. Higher gives finer control near centre.
        inline constexpr double EXPO = 0.5;
        // Speed multiplier while L1 is held.
        inline constexpr double FINE_SCALE = 0.2;
    }

    // ---------------------------------------------------------------
    // Browser view + snapshots (see docs/cameras.md, "Viewing and snapshots").
    // ---------------------------------------------------------------
    namespace Stream {
        inline constexpr int WEB_PORT = 8080;          // http://<pi>:8080/
        inline constexpr double VIEW_MAX_FPS = 15.0;   // browser frame rate
        inline constexpr int VIEW_MAX_WIDTH = 1024;    // wider images are scaled down
        inline constexpr int JPEG_QUALITY = 80;
        // Start the Basler stream at launch (Square still toggles it).
        inline constexpr bool AUTOSTART_CAMERA = true;
        // Full-resolution PNGs from R1 / the page's Snapshot button.
        inline constexpr const char* SNAPSHOT_DIR = TURRET_SOURCE_DIR "/snapshots";
    }

    // ---------------------------------------------------------------
    // Basler stereo pair (see docs/cameras.md, include/camera/vision.h).
    // A role with a serial only uses that camera; an empty serial takes any
    // camera not already claimed. One camera connected -> mono mode,
    // both -> stereo.
    // ---------------------------------------------------------------
    namespace Stereo {
        inline constexpr const char* LEFT_SERIAL = "";           // not connected yet
        inline constexpr const char* RIGHT_SERIAL = "21720592";  // acA2000-165um
        inline constexpr const char* PIXEL_FORMAT = "Mono8";
        inline constexpr int ROI_WIDTH = 640;   // 0 = full sensor
        inline constexpr int ROI_HEIGHT = 480;  // 0 = full sensor
        inline constexpr double EXPOSURE_US = 2000.0;
    }
}
