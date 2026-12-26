#pragma once
// HTTP + WebSocket server. The protocol is documented in docs/api.md.

#include <memory>
#include <string>

#include "turret/calib/calibration_control.h"
#include "turret/camera/camera_service.h"
#include "turret/core/commands.h"
#include "turret/core/config.h"
#include "turret/core/network.h"
#include "turret/core/state.h"
#include "turret/input/web_source.h"
#include "turret/track/tracker_control.h"

namespace turret::web {

struct ServerDeps {
    const StateStore* state = nullptr;
    MotionCommandQueue* motion = nullptr;
    WebSource* source = nullptr;
    camera::CameraService* cameras = nullptr;  // may be null
    camera::VideoFeed* video = nullptr;        // may be null
    NetworkControl* network = nullptr;         // may be null
    TrackerControl* tracker = nullptr;         // may be null
    CalibrationControl* calibration = nullptr; // may be null
    std::string service_name;
    std::string snapshot_dir;
    std::string version;
};

class Server {
public:
    Server(const WebConfig& config, ServerDeps deps);
    ~Server();
    bool Start(std::string* error);  // false if the port can't be bound
    void Stop();                     // closes every connection; bounded time
    int port() const;                // actual port (config port 0 = any)

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace turret::web
