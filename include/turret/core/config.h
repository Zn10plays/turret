#pragma once
// Everything configurable, loaded from one YAML file (config/turret.yaml).
// Every key is optional; unknown keys and out-of-range values are errors, so
// typos are caught at start-up instead of being ignored.

#include <string>
#include <vector>

#include "turret/input/teleop.h"
#include "turret/motion/gimbal.h"

namespace turret {

struct MotionConfig {
    std::string driver = "moteus";      // moteus / sim / none
    GimbalConfig gimbal;
    TeleopConfig teleop;
    double lost_source_disarm_s = 5.0;  // active source vanished: hold, then disarm
    double retry_s = 2.0;               // while motors are unavailable
    // Refuse to arm until someone confirms the position, whenever it may have
    // changed unnoticed. Off only makes sense with an encoder on the output.
    bool check_position = true;
    std::string position_file;          // from service.state_dir; empty = not saved
};

struct TriggerConfig {
    std::string driver = "none";        // sysfs / sim / none
    int pwm_gpio = 13;                  // 12 or 13: the pins with hardware PWM
    int dir_gpio = 12;                  // held low all the time; -1 = none
    double frequency_hz = 15000;
    double min_duty = 0.40;             // trigger just pressed
    double max_duty = 0.55;             // all the way; released is always 0
};

struct TrackConfig {
    bool enabled = true;
    double max_fps = 120;               // frames looked at per second, at most
    double latency_ms = 12;             // from result to the gimbal moving
    double max_speed = 0.5;             // rev/s, faster targets are dropped
    double coast_ms = 250;              // lost: carry on as predicted this long
    double reacquire_ms = 2000;         // then search this long before giving up
    bool move_roi = false;              // shift the camera's ROI after the target
};

struct InputConfig {
    bool ps4_enabled = true;
    int web_jog_timeout_ms = 300;
};

struct CameraPreset {
    std::string name;
    int width = 0, height = 0;          // 0 = full sensor; ROI starts centred
    double exposure_us = 2000.0;
    double gain_db = -1.0;              // < 0 = leave as is
    double frame_rate_hz = 0.0;         // 0 = as fast as possible
};

struct CamerasConfig {
    std::string driver = "basler";      // basler / sim / none
    bool autostart = true;
    std::string left_serial, right_serial;   // empty = any unclaimed camera
    std::string pixel_format = "Mono8";
    std::string sync = "auto";          // auto / cable / software / free
    std::string default_preset = "fast";
    std::vector<CameraPreset> presets;
    int sim_count = 1;                  // sim driver: cameras present at start (0-2)
    double hotplug_poll_s = 2.0;
    // Used until a camera has been calibrated. 0 = unknown, a guess is used.
    double lens_mm = 0;                 // focal length printed on the lens
    double pixel_um = 5.5;              // acA2000-165um
    std::string calibration_dir;        // from service.state_dir; empty = not saved
    // Browser view
    double view_fps = 15.0;
    int view_max_width = 1024;
    int jpeg_quality = 80;
    // Snapshots
    std::string snapshot_dir = "snapshots";
    int snapshot_min_free_mb = 300;     // refuse to save below this much free disk
};

struct WebConfig {
    bool enabled = true;
    std::string bind = "0.0.0.0";
    int port = 8080;
    std::string root = "web";           // folder with index.html
};

struct ServiceConfig {
    std::string name = "turret";        // shown in the UI, e.g. "turret (dev)"
    std::string loan_socket;            // empty = no borrowing
    std::string state_dir;              // user presets etc.; empty = not saved
    bool network_control = false;       // allow hotspot switching from the UI
};

struct Config {
    ServiceConfig service;
    MotionConfig motion;
    InputConfig input;
    TriggerConfig trigger;
    TrackConfig track;
    CamerasConfig cameras;
    WebConfig web;
};

// Relative paths in the file are resolved against the file's own folder.
// Throws std::runtime_error with a readable message.
Config LoadConfig(const std::string& path);
Config ParseConfig(const std::string& yaml, const std::string& base_dir = ".");

}  // namespace turret
