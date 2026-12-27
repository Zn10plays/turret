#include "turret/camera/orientation_store.h"

#include <filesystem>

#include <yaml-cpp/yaml.h>

#include "turret/core/atomic_file.h"
#include "turret/core/log.h"

namespace turret::camera {

OrientationStore::OrientationStore(const std::string& state_dir) {
    if (!state_dir.empty()) path_ = (std::filesystem::path(state_dir) / "cameras.yaml").string();
}

OrientationStore::Flags OrientationStore::Load() const {
    Flags f{};
    std::error_code ec;
    if (path_.empty() || !std::filesystem::exists(path_, ec)) return f;
    try {
        const YAML::Node doc = YAML::LoadFile(path_);
        f = {doc["left"]["upside_down"].as<bool>(), doc["right"]["upside_down"].as<bool>()};
    } catch (const std::exception& e) {
        LOG_WARN("camera") << "cannot read " << path_ << ": " << e.what() << "; cameras taken as upright";
        return {};
    }
    return f;
}

bool OrientationStore::Save(const Flags& f, std::string* error) const {
    if (path_.empty()) return true;
    const auto word = [](bool b) { return b ? "true" : "false"; };
    const std::string text = std::string("# Written by turretd (Camera panel of the web page).\n") +
                             "left: {upside_down: " + word(f[0]) + "}\nright: {upside_down: " + word(f[1]) + "}\n";
    if (WriteFileAtomic(path_, text, error)) return true;
    LOG_WARN("camera") << "cannot save " << path_ << ": " << *error;
    return false;
}

}  // namespace turret::camera
