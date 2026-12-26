#include "turret/track/tracker.h"

namespace turret {

Tracker::Tracker(const TrackConfig& config, Deps deps) : config_(config), deps_(std::move(deps)) {}
Tracker::~Tracker() { Stop(); }
void Tracker::Start() {}
void Tracker::Stop() {}
bool Tracker::Lock(const std::string&, double, double, bool, std::string* error) {
    *error = "tracking is not implemented yet";
    return false;
}
void Tracker::Drop() {}
SourceInput Tracker::Read(Clock::time_point) { return {}; }
void Tracker::Overridden() {}

}  // namespace turret
