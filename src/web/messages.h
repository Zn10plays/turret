#pragma once
// JSON <-> plain structs for the messages in docs/api.md.

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "http_util.h"
#include "turret/camera/camera_service.h"
#include "turret/core/log.h"
#include "turret/core/network.h"
#include "turret/core/state.h"

namespace turret::web {

struct ClientMessage {
    enum class Type { Unknown, Disarm, Ping, Acquire, Release, Jog, Arm, Home, Goto, ConfirmPosition,
                      Aim, Trigger, Track, TrackStop, Crosshair, Calibrate, Stream, Camera,
                      Preset, PresetSave, PresetDelete, Snapshot, Hotspot };
    Type type = Type::Unknown;
    std::string id;             // as JSON, empty if the message had none
    std::optional<double> sent_ms;   // by the sender's clock
    bool flag = false;          // force / fine / on
    double yaw = 0, pitch = 0;
    double x = 0, y = 0;        // full sensor pixels
    std::optional<double> taken_ms;  // `t` of the picture they were chosen in
    double value = 0;           // trigger
    std::string name;           // camera or preset
    std::string action;         // calibrate
    camera::CameraSettings settings;

    // Starts or continues something, so it must not be obeyed late.
    bool MustBeOnTime() const {
        switch (type) {
            case Type::Acquire: case Type::Arm: case Type::Home: case Type::Goto:
            case Type::ConfirmPosition: case Type::Aim: case Type::Track: return true;
            case Type::Jog: return yaw != 0 || pitch != 0;
            case Type::Trigger: return value > 0;
            default: return false;
        }
    }
};

// False with *error if the message must not be acted on; type and id are still
// filled in as far as they could be read. A disarm is valid whatever else the
// message contains.
bool ParseMessage(std::string_view text, ClientMessage* out, std::string* error);

// The state message is the same for everyone except `control`, which goes
// between the two parts when it is sent.
struct StateParts { std::string head, tail; };
StateParts StateJson(const SystemState& s, const NetworkStatus& n);
std::string JoinState(const StateParts& parts, uint64_t holder, uint64_t client);

std::string HelloJson(uint64_t client, const std::string& service, const std::string& version);
std::string ResultJson(const std::string& id, bool ok, const std::string& error);
std::string LogEntryJson(const LogEntry& e);
std::string SnapshotsJson(const std::vector<SnapshotInfo>& list);
std::string StatusJson(bool ok, const std::string& error);  // body of plain HTTP replies

}  // namespace turret::web
