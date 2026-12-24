#pragma once
// Which networks the Pi is on, and switching between known Wi-Fi and the
// fallback hotspot. NmNetwork (src/core/network_nm.cpp) uses nmcli.

#include <string>
#include <vector>

namespace turret {

struct NetworkStatus {
    struct Address { std::string interface, ip; };
    bool available = false;        // NetworkManager reachable and control allowed
    std::string mode = "offline";  // wifi / hotspot / offline (Wi-Fi interface only)
    std::string ssid;
    int signal = 0;                // 0-100, wifi mode
    std::vector<Address> addresses;
};

class NetworkControl {
public:
    virtual ~NetworkControl() = default;
    virtual NetworkStatus Get() = 0;  // cached, quick
    // Queued; the caller's connection may drop as a result.
    virtual bool StartHotspot(std::string* error) = 0;
    virtual bool UseWifi(std::string* error) = 0;
};

}  // namespace turret
