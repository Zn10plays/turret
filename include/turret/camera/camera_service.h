#pragma once
// What the rest of the program (web server, PS4 buttons) may ask of the
// cameras. Implemented by CameraManager. All calls are thread-safe and return
// quickly: work is queued to the camera thread and results show up in
// VisionStatus. A false return means the request was refused; see *error.

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace turret::camera {

struct CameraSettings {  // unset = unchanged
    std::optional<int> width, height;        // 0 = full sensor
    std::optional<int> offset_x, offset_y;   // < 0 = centre; live while streaming
    std::optional<double> exposure_us, gain_db;
    std::optional<double> frame_rate_hz;     // 0 = as fast as possible
    std::optional<bool> auto_exposure;
    std::optional<bool> upside_down;         // how it is mounted; saved, not part of presets
};

class CameraService {
public:
    virtual ~CameraService() = default;
    virtual void SetStreaming(bool on) = 0;
    // camera: "left", "right" or "" for all. In stereo, size changes always
    // apply to both.
    virtual bool ApplySettings(const std::string& camera, const CameraSettings& s, std::string* error) = 0;
    virtual bool ApplyPreset(const std::string& name, std::string* error) = 0;
    // Save the current settings under a name / delete a saved one (presets
    // from the config file cannot be replaced or deleted).
    virtual bool SavePreset(const std::string& name, std::string* error) = 0;
    virtual bool DeletePreset(const std::string& name, std::string* error) = 0;
    virtual bool RequestSnapshot(std::string* message) = 0;
    // Move the ROI by this many pixels (PS4 D-pad).
    virtual void NudgeRoi(int dx, int dy) = 0;
};

struct Jpeg {
    std::shared_ptr<const std::vector<unsigned char>> data;
    uint64_t seq = 0;
    std::string note;   // about this picture, for the viewer (one line); may be empty
};

// Browser video. Encoding only happens for cameras with viewers.
class VideoFeed {
public:
    virtual ~VideoFeed() = default;
    virtual void AddViewer(const std::string& camera) = 0;
    virtual void RemoveViewer(const std::string& camera) = 0;
    // Wait for an image newer than after_seq. False on timeout.
    virtual bool WaitNext(const std::string& camera, uint64_t after_seq, int timeout_ms, Jpeg* out) = 0;
};

}  // namespace turret::camera
