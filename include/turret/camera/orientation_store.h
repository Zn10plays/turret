#pragma once
// Which cameras are mounted upside down, kept in <state_dir>/cameras.yaml.
// Goes with the place (left, right) and not with a preset: it only changes when
// somebody turns the holder.

#include <array>
#include <string>

namespace turret::camera {

class OrientationStore {
public:
    using Flags = std::array<bool, 2>;   // left, right

    explicit OrientationStore(const std::string& state_dir);   // empty: nothing is kept
    Flags Load() const;                  // a damaged file is logged and ignored
    bool Save(const Flags& upside_down, std::string* error) const;

private:
    std::string path_;
};

}  // namespace turret::camera
