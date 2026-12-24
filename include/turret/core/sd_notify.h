#pragma once
// Tells systemd that the service is ready and still alive, without linking
// libsystemd. Does nothing when not started by systemd.
//
//   SdNotify("READY=1");
//   if (auto ms = SdWatchdogMs()) every ms/2, while healthy: SdNotify("WATCHDOG=1");
//   SdNotify("STOPPING=1");
// "STATUS=text" shows up in `systemctl status`.

#include <string>

namespace turret {

bool SdNotify(const std::string& state);  // true if systemd got it
int SdWatchdogMs();                       // WatchdogSec= of the unit; 0 = off

}  // namespace turret
