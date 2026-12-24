// NetworkManager (with a fake nmcli) and systemd notification.
#include <catch2/catch_test_macros.hpp>

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <sstream>
#include <thread>

#include "turret/core/network_nm.h"
#include "turret/core/sd_notify.h"

using namespace turret;
namespace fs = std::filesystem;

namespace {

struct FakeNm {
    FakeNm() {
        char tmpl[] = "/tmp/turret-nm-XXXXXX";
        dir = ::mkdtemp(tmpl);
        options.nmcli = dir + "/nmcli";
        options.choice_file = dir + "/run/choice";
        options.refresh_ms = 50;
        options.control = true;
        Active("Home");
        // Logs its arguments; the "active" file is the connection on wlan0.
        std::ofstream f(options.nmcli);
        f << "#!/bin/sh\ncd " << dir << R"SH(
echo "$*" >> log
case "$*" in
  *DEVICE,TYPE*) echo "eth0:ethernet:connected:direct-ethernet"
     if [ -s active ]; then echo "wlan0:wifi:connected:$(cat active)"; else echo "wlan0:wifi:disconnected:"; fi ;;
  *802-11-wireless.ssid*) echo "802-11-wireless.ssid:turret" ;;
  *ACTIVE,SIGNAL*) echo "no:90:Other"; printf '%s\n' 'yes:56:Caf\: \\ $(touch pwned)' ;;
  *"connection up"*) printf turret-hotspot > active ;;
  *"connection down"*) printf Home > active ;;
esac
)SH";
        f.close();
        fs::permissions(options.nmcli, fs::perms(0755));
    }
    ~FakeNm() { fs::remove_all(dir); }
    void Active(const std::string& c) const { std::ofstream(dir + "/active") << c; }
    std::string File(const std::string& name) const {
        std::ifstream f(dir + "/" + name);
        std::stringstream s;
        s << f.rdbuf();
        return s.str();
    }
    std::string dir;
    NmOptions options;
};

bool Eventually(const std::function<bool()>& f) {
    for (int i = 0; i < 500; ++i) {
        if (f()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
}

}  // namespace

TEST_CASE("nmcli escaping") {
    using V = std::vector<std::string>;
    CHECK(SplitNmcli("a:b") == V{"a", "b"});
    CHECK(SplitNmcli("yes:My\\:Net\\\\x:") == V{"yes", "My:Net\\x", ""});
    CHECK(SplitNmcli("") == V{""});
    CHECK(SplitNmcli("a\\") == V{"a\\"});
}

TEST_CASE("RunCommand") {
    CHECK(RunCommand({"sh", "-c", "echo out; echo err >&2; exit 3"}, 5000).exit_code == 3);
    CHECK(RunCommand({"echo", "$(id); x"}, 5000).output == "$(id); x\n");
    CHECK(RunCommand({"/no/such/program"}, 5000).exit_code == 127);
    const auto t = std::chrono::steady_clock::now();
    CHECK(RunCommand({"sleep", "30"}, 100).exit_code == -1);
    CHECK(std::chrono::steady_clock::now() - t < std::chrono::seconds(3));
}

TEST_CASE("status: Wi-Fi, hotspot, offline") {
    FakeNm nm;
    auto s = QueryNetwork(nm.options);
    CHECK(s.available);
    CHECK(s.mode == "wifi");
    CHECK(s.ssid == "Caf: \\ $(touch pwned)");
    CHECK(s.signal == 56);
    CHECK_FALSE(fs::exists(nm.dir + "/pwned"));
    nm.Active("turret-hotspot");
    s = QueryNetwork(nm.options);
    CHECK(s.mode == "hotspot");
    CHECK(s.ssid == "turret");
    nm.Active("");
    CHECK(QueryNetwork(nm.options).mode == "offline");
}

TEST_CASE("switching writes the manual choice") {
    FakeNm nm;
    NmNetwork net(nm.options);
    std::string error;
    REQUIRE(Eventually([&] { return net.Get().mode == "wifi"; }));
    REQUIRE(net.StartHotspot(&error));
    CHECK(Eventually([&] { return net.Get().mode == "hotspot"; }));
    CHECK(nm.File("run/choice") == "hotspot\n");
    REQUIRE(net.UseWifi(&error));
    CHECK(Eventually([&] { return net.Get().mode == "wifi"; }));
    CHECK(nm.File("run/choice") == "auto\n");
    CHECK(nm.File("log").find("eth0") == std::string::npos);
}

TEST_CASE("control disabled: status works, switching does not") {
    FakeNm nm;
    nm.options.control = false;
    NmNetwork net(nm.options);
    REQUIRE(Eventually([&] { return net.Get().mode == "wifi"; }));
    CHECK_FALSE(net.Get().available);
    std::string error;
    CHECK_FALSE(net.StartHotspot(&error));
    CHECK(error.find("config") != std::string::npos);
    CHECK(nm.File("log").find("connection up") == std::string::npos);
    CHECK_FALSE(fs::exists(nm.options.choice_file));
}

TEST_CASE("no nmcli installed") {
    NmOptions o;
    o.control = true;
    o.nmcli = "/no/such/nmcli";
    NmNetwork net(o);
    std::string error;
    CHECK_FALSE(net.StartHotspot(&error));
    CHECK_FALSE(error.empty());
    CHECK_FALSE(net.Get().available);
    CHECK(net.Get().mode == "offline");
}

TEST_CASE("sd_notify") {
    ::unsetenv("NOTIFY_SOCKET");
    ::unsetenv("WATCHDOG_USEC");
    CHECK_FALSE(SdNotify("READY=1"));
    CHECK(SdWatchdogMs() == 0);

    char tmpl[] = "/tmp/turret-sd-XXXXXX";
    const std::string dir = ::mkdtemp(tmpl), path = dir + "/n";
    const int fd = ::socket(AF_UNIX, SOCK_DGRAM, 0);
    sockaddr_un a{};
    a.sun_family = AF_UNIX;
    std::strcpy(a.sun_path, path.c_str());
    REQUIRE(::bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof(a)) == 0);
    ::setenv("NOTIFY_SOCKET", path.c_str(), 1);
    REQUIRE(SdNotify("READY=1"));
    char buf[64];
    const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
    CHECK(std::string(buf, static_cast<size_t>(n)) == "READY=1");
    ::setenv("WATCHDOG_USEC", "10000000", 1);
    CHECK(SdWatchdogMs() == 10000);
    ::setenv("WATCHDOG_PID", "1", 1);
    CHECK(SdWatchdogMs() == 0);
    for (const char* v : {"NOTIFY_SOCKET", "WATCHDOG_USEC", "WATCHDOG_PID"}) ::unsetenv(v);
    ::close(fd);
    fs::remove_all(dir);
}
