#pragma once
// Camera presets: the fixed ones from the config file plus those saved from
// the web page, kept in <state_dir>/presets.yaml.

#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "turret/camera/camera_service.h"
#include "turret/core/config.h"

namespace turret::camera {

// Everything adjustable about one camera, always complete.
struct RoleSettings {
    int width = 0, height = 0;           // 0 = full sensor
    int offset_x = -1, offset_y = -1;    // < 0 = centred
    double exposure_us = 2000.0;
    double gain_db = -1.0;               // < 0 = leave as is
    double frame_rate_hz = 0.0;          // 0 = as fast as possible
    bool auto_exposure = false;
};

struct NamedPreset {
    std::string name;
    RoleSettings role[2];                // left, right
};

// Finite and in a sane range (the sensor's own limits are applied later).
bool ValidateSettings(const CameraSettings& s, std::string* error);

class PresetStore {
public:
    // Empty state_dir: saved presets are lost on exit. A damaged file is
    // logged and skipped, never fatal.
    PresetStore(const std::vector<CameraPreset>& builtin, const std::string& state_dir);

    std::optional<NamedPreset> Find(const std::string& name) const;
    std::vector<std::string> Names() const;
    // Both write the file before returning.
    bool Save(const NamedPreset& preset, std::string* error);
    bool Delete(const std::string& name, std::string* error);

private:
    void Load();
    bool WriteFile(const std::vector<NamedPreset>& user, std::string* error) const;
    bool IsBuiltin(const std::string& name) const;

    std::vector<NamedPreset> builtin_;
    std::string dir_, path_;
    std::mutex write_mutex_;     // one Save/Delete at a time; taken first
    mutable std::mutex mutex_;   // user_; not held during disk access
    std::vector<NamedPreset> user_;
};

}  // namespace turret::camera
