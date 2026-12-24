#include "turret/camera/preset_store.h"

#include <algorithm>
#include <cmath>
#include <cerrno>
#include <cstring>
#include <filesystem>

#include <fcntl.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include "turret/core/log.h"

namespace turret::camera {
namespace {

constexpr size_t kMaxUserPresets = 50;
const char* const kRoles[2] = {"left", "right"};

bool ValidName(const std::string& name) {
    if (name.empty() || name.size() > 40 || name.front() == ' ' || name.back() == ' ') return false;
    return std::all_of(name.begin(), name.end(), [](char c) {
        return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') ||
               c == ' ' || c == '_' || c == '-';
    });
}

RoleSettings ReadRole(const YAML::Node& n) {
    RoleSettings r;
    r.width = n["width"].as<int>();
    r.height = n["height"].as<int>();
    r.offset_x = n["offset_x"].as<int>(-1);
    r.offset_y = n["offset_y"].as<int>(-1);
    r.exposure_us = n["exposure_us"].as<double>();
    r.gain_db = n["gain_db"].as<double>(-1.0);
    r.frame_rate_hz = n["frame_rate_hz"].as<double>(0.0);
    r.auto_exposure = n["auto_exposure"].as<bool>(false);

    CameraSettings s;
    s.width = r.width;
    s.height = r.height;
    s.offset_x = r.offset_x;
    s.offset_y = r.offset_y;
    s.exposure_us = r.exposure_us;
    if (r.gain_db != -1.0) s.gain_db = r.gain_db;
    s.frame_rate_hz = r.frame_rate_hz;
    std::string error;
    if (!ValidateSettings(s, &error)) throw std::runtime_error(error);
    return r;
}

}  // namespace

bool ValidateSettings(const CameraSettings& s, std::string* error) {
    auto check = [&](const char* name, const auto& v, double lo, double hi) {
        if (!v) return true;
        const double d = static_cast<double>(*v);
        if (std::isfinite(d) && d >= lo && d <= hi) return true;
        if (error) {
            *error = std::string(name) + " must be between " + std::to_string(static_cast<long>(lo)) +
                     " and " + std::to_string(static_cast<long>(hi));
        }
        return false;
    };
    return check("width", s.width, 0, 20000) && check("height", s.height, 0, 20000) &&
           check("offset_x", s.offset_x, -20000, 20000) && check("offset_y", s.offset_y, -20000, 20000) &&
           check("exposure_us", s.exposure_us, 1, 10e6) && check("gain_db", s.gain_db, 0, 48) &&
           check("frame_rate_hz", s.frame_rate_hz, 0, 10000);
}

PresetStore::PresetStore(const std::vector<CameraPreset>& builtin, const std::string& state_dir)
    : dir_(state_dir) {
    for (const auto& p : builtin) {
        NamedPreset n;
        n.name = p.name;
        RoleSettings& r = n.role[0];
        r.width = p.width;
        r.height = p.height;
        r.exposure_us = p.exposure_us;
        r.gain_db = p.gain_db;
        r.frame_rate_hz = p.frame_rate_hz;
        n.role[1] = r;
        builtin_.push_back(std::move(n));
    }
    if (dir_.empty()) return;
    path_ = (std::filesystem::path(dir_) / "presets.yaml").string();
    Load();
}

void PresetStore::Load() {
    std::error_code ec;
    if (!std::filesystem::exists(path_, ec)) return;
    try {
        const YAML::Node doc = YAML::LoadFile(path_);
        if (!doc["presets"].IsSequence()) throw std::runtime_error("no preset list");
        for (const auto& n : doc["presets"]) {
            try {
                NamedPreset p;
                p.name = n["name"].as<std::string>();
                if (!ValidName(p.name)) throw std::runtime_error("bad name");
                for (int i = 0; i < 2; ++i) p.role[i] = ReadRole(n[kRoles[i]]);
                const bool dup = std::any_of(user_.begin(), user_.end(), [&](const auto& u) { return u.name == p.name; });
                // The config file wins if it now has a preset of that name.
                if (dup || IsBuiltin(p.name) || user_.size() >= kMaxUserPresets) continue;
                user_.push_back(std::move(p));
            } catch (const std::exception& e) {
                LOG_WARN("camera") << path_ << ": skipping a preset: " << e.what();
            }
        }
    } catch (const std::exception& e) {
        LOG_WARN("camera") << "cannot read saved presets from " << path_ << ": " << e.what();
        // Saving will replace the file, so keep what was there.
        std::filesystem::rename(path_, path_ + ".bad", ec);
    }
}

bool PresetStore::IsBuiltin(const std::string& name) const {
    return std::any_of(builtin_.begin(), builtin_.end(), [&](const auto& p) { return p.name == name; });
}

std::optional<NamedPreset> PresetStore::Find(const std::string& name) const {
    for (const auto& p : builtin_) if (p.name == name) return p;
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& p : user_) if (p.name == name) return p;
    return std::nullopt;
}

std::vector<std::string> PresetStore::Names() const {
    std::vector<std::string> out;
    for (const auto& p : builtin_) out.push_back(p.name);
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& p : user_) out.push_back(p.name);
    return out;
}

bool PresetStore::Save(const NamedPreset& preset, std::string* error) {
    if (!ValidName(preset.name)) {
        *error = "a preset name is 1-40 letters, digits, spaces, - or _";
        return false;
    }
    if (IsBuiltin(preset.name)) {
        *error = "this preset comes from the config file and cannot be replaced";
        return false;
    }
    std::lock_guard<std::mutex> writing(write_mutex_);
    std::vector<NamedPreset> next;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        next = user_;
    }
    const auto it = std::find_if(next.begin(), next.end(), [&](const auto& p) { return p.name == preset.name; });
    if (it != next.end()) *it = preset;
    else if (next.size() >= kMaxUserPresets) { *error = "too many presets, delete one first"; return false; }
    else next.push_back(preset);
    if (!WriteFile(next, error)) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    user_ = std::move(next);
    return true;
}

bool PresetStore::Delete(const std::string& name, std::string* error) {
    if (IsBuiltin(name)) {
        *error = "this preset comes from the config file and cannot be deleted";
        return false;
    }
    std::lock_guard<std::mutex> writing(write_mutex_);
    std::vector<NamedPreset> next;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        next = user_;
    }
    const auto it = std::find_if(next.begin(), next.end(), [&](const auto& p) { return p.name == name; });
    if (it == next.end()) { *error = "no such preset"; return false; }
    next.erase(it);
    if (!WriteFile(next, error)) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    user_ = std::move(next);
    return true;
}

// Written next to the old file and renamed over it, so a power cut leaves
// either the old or the new version.
bool PresetStore::WriteFile(const std::vector<NamedPreset>& user, std::string* error) const {
    if (path_.empty()) return true;
    YAML::Emitter y;
    y << YAML::Comment("Written by turretd (presets saved from the web page).");
    y << YAML::BeginMap << YAML::Key << "presets" << YAML::Value << YAML::BeginSeq;
    for (const auto& p : user) {
        y << YAML::BeginMap << YAML::Key << "name" << YAML::Value << YAML::DoubleQuoted << p.name;
        for (int i = 0; i < 2; ++i) {
            const RoleSettings& r = p.role[i];
            y << YAML::Key << kRoles[i] << YAML::Value << YAML::Flow << YAML::BeginMap
              << YAML::Key << "width" << YAML::Value << r.width
              << YAML::Key << "height" << YAML::Value << r.height
              << YAML::Key << "offset_x" << YAML::Value << r.offset_x
              << YAML::Key << "offset_y" << YAML::Value << r.offset_y
              << YAML::Key << "exposure_us" << YAML::Value << r.exposure_us
              << YAML::Key << "gain_db" << YAML::Value << r.gain_db
              << YAML::Key << "frame_rate_hz" << YAML::Value << r.frame_rate_hz
              << YAML::Key << "auto_exposure" << YAML::Value << r.auto_exposure << YAML::EndMap;
        }
        y << YAML::EndMap;
    }
    y << YAML::EndSeq << YAML::EndMap;
    const std::string text = std::string(y.c_str()) + "\n";

    std::error_code ec;
    std::filesystem::create_directories(dir_, ec);
    const std::string tmp = path_ + ".tmp";
    const int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    bool ok = fd >= 0;
    if (ok) {
        ok = ::write(fd, text.data(), text.size()) == static_cast<ssize_t>(text.size()) && ::fsync(fd) == 0;
        const int saved = errno;
        ::close(fd);
        errno = saved;
    }
    if (ok) ok = ::rename(tmp.c_str(), path_.c_str()) == 0;
    if (!ok) {
        *error = std::string("cannot save presets: ") + std::strerror(errno);
        LOG_WARN("camera") << *error << " (" << path_ << ")";
        if (fd >= 0) ::unlink(tmp.c_str());
    }
    return ok;
}

}  // namespace turret::camera
