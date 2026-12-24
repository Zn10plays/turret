#pragma once
// NetworkControl through NetworkManager's nmcli. Also used by turretctl.
//
// The hotspot is the NetworkManager profile "turret-hotspot" made by
// deploy/install.sh. A manual choice is written to a file that the fallback
// watcher (deploy/turret-hotspot-watch) reads: "hotspot" = keep the hotspot up,
// "auto" or no file = the watcher decides. It lives in /run, so a reboot
// clears it.

#include <memory>
#include <string>
#include <vector>

#include "turret/core/network.h"

namespace turret {

struct CommandResult {
    int exit_code = -1;    // 127 = could not be started, -1 = killed or timed out
    std::string output;    // stdout
    std::string error;     // stderr, or what went wrong
    bool ok() const { return exit_code == 0; }
};
// Runs a program directly, never through a shell, and kills it on timeout.
CommandResult RunCommand(const std::vector<std::string>& argv, int timeout_ms);

// Splits one line of `nmcli -t` output, where \: and \\ are escapes.
std::vector<std::string> SplitNmcli(const std::string& line);

// The IPv4 addresses that are up, without loopback.
std::vector<NetworkStatus::Address> LocalAddresses();

struct NmOptions {
    bool control = false;               // service.network_control
    std::string wifi_interface = "wlan0";
    std::string hotspot_profile = "turret-hotspot";
    std::string choice_file = "/run/turret/network-choice";
    std::string nmcli = "nmcli";
    int refresh_ms = 5000;
};

// Asks NetworkManager now; takes up to a few seconds.
NetworkStatus QueryNetwork(const NmOptions& options);
// Records the manual choice and switches; blocks until done. "Wi-Fi" only drops
// the hotspot: NetworkManager then picks a known network, and if there is none
// the watcher brings the hotspot back.
bool SwitchToHotspot(const NmOptions& options, std::string* error);
bool SwitchToWifi(const NmOptions& options, std::string* error);

class NmNetwork : public NetworkControl {
public:
    explicit NmNetwork(NmOptions options);  // starts the refresh thread
    ~NmNetwork() override;                  // may wait for a running switch

    NetworkStatus Get() override;
    bool StartHotspot(std::string* error) override;
    bool UseWifi(std::string* error) override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace turret
