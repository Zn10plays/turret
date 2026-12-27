#pragma once
// Replaces a file in one step: written next to the old one and renamed over
// it, so a power cut leaves either the old or the new version.

#include <string>

namespace turret {

// Creates the folder if needed. On failure *error says why (without the path)
// and the old file is untouched.
bool WriteFileAtomic(const std::string& path, const std::string& text, std::string* error);

}  // namespace turret
