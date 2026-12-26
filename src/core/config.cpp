#include "turret/core/config.h"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <stdexcept>

namespace turret {
namespace {

[[noreturn]] void Fail(const std::string& msg) { throw std::runtime_error("config: " + msg); }

// One YAML map. Tracks which keys were read so leftovers can be reported.
class Section {
public:
    Section(YAML::Node node, std::string path) : node_(std::move(node)), path_(std::move(path)) {
        if (node_ && !node_.IsNull() && !node_.IsMap()) Fail(path_ + " must be a map");
    }

    Section Sub(const std::string& key) {
        seen_.insert(key);
        return Section(Has(key) ? node_[key] : YAML::Node(), Path(key));
    }
    YAML::Node Raw(const std::string& key) {
        seen_.insert(key);
        return Has(key) ? node_[key] : YAML::Node(YAML::NodeType::Undefined);
    }
    template <typename T>
    void Get(const std::string& key, T& out) {
        seen_.insert(key);
        if (!Has(key)) return;
        try {
            out = node_[key].as<T>();
        } catch (const YAML::Exception&) {
            Fail(Path(key) + " has the wrong type");
        }
    }
    template <typename T>
    void Num(const std::string& key, T& out, double lo, double hi) {
        Get(key, out);
        const double v = static_cast<double>(out);
        if (!std::isfinite(v) || v < lo || v > hi) {
            std::ostringstream os;
            os << Path(key) << " = " << v << " is outside " << lo << " .. " << hi;
            Fail(os.str());
        }
    }
    void Choice(const std::string& key, std::string& out, const std::set<std::string>& allowed) {
        Get(key, out);
        if (allowed.count(out)) return;
        std::string list;
        for (const auto& a : allowed) list += (list.empty() ? "" : ", ") + a;
        Fail(Path(key) + " = '" + out + "', expected one of: " + list);
    }
    void Done() const {
        if (!node_ || !node_.IsMap()) return;
        for (const auto& kv : node_) {
            const auto k = kv.first.as<std::string>();
            if (!seen_.count(k)) Fail("unknown key " + Path(k));
        }
    }

private:
    bool Has(const std::string& key) const {
        if (!node_ || !node_.IsMap()) return false;
        const YAML::Node& n = node_;
        return n[key].IsDefined() && !n[key].IsNull();
    }
    std::string Path(const std::string& k) const { return path_.empty() ? k : path_ + "." + k; }
    YAML::Node node_;
    std::string path_;
    std::set<std::string> seen_;
};

void ReadAxis(Section s, AxisConfig& a) {
    constexpr double L = kHardTravelLimitRev;
    s.Num("motor_id", a.motor_id, 1, 126);
    s.Num("can_bus", a.can_bus, 1, 5);
    s.Num("direction", a.direction, -1, 1);
    if (std::abs(a.direction) != 1.0) Fail(a.name + ".direction must be 1 or -1");
    s.Num("min_rev", a.min_rev, -L, L);
    s.Num("max_rev", a.max_rev, -L, L);
    if (a.min_rev >= a.max_rev) Fail(a.name + ": min_rev must be below max_rev");
    s.Num("max_speed", a.max_speed, 0.001, 2);
    s.Num("accel_limit", a.accel_limit, 0.01, 20);
    s.Num("goto_speed", a.goto_speed, 0.001, 2);
    if (a.goto_speed > a.max_speed) Fail(a.name + ": goto_speed must not be above max_speed");
    s.Num("max_torque", a.max_torque, 0.01, 10);
    s.Num("gear_ratio", a.gear_ratio, 1, 100);
    s.Get("starts_near_zero", a.starts_near_zero);
    s.Done();
}

void ReadStick(Section s, StickProfile& p) {
    s.Num("gain", p.gain_rev_s, 0, 5);
    s.Num("max", p.max_rev_s, 0, 5);
    s.Num("deadzone", p.deadzone, 0.01, 0.9);
    s.Num("expo", p.expo, 0, 1);
    s.Done();
}

std::string Resolve(const std::string& p, const std::string& base) {
    if (p.empty() || p[0] == '/') return p;
    return (std::filesystem::path(base) / p).lexically_normal().string();
}

}  // namespace

Config ParseConfig(const std::string& yaml, const std::string& base_dir) {
    Config c;
    GimbalConfig& g = c.motion.gimbal;
    g.yaw.name = "yaw";
    g.yaw.motor_id = 2;
    g.yaw.can_bus = 1;
    g.yaw.max_speed = 1.0;
    g.yaw.accel_limit = 4.0;
    g.yaw.goto_speed = 0.5;
    g.pitch.name = "pitch";
    g.pitch.motor_id = 1;
    g.pitch.can_bus = 3;
    g.pitch.max_speed = 0.4;
    g.pitch.accel_limit = 1.5;
    g.pitch.goto_speed = 0.2;
    g.pitch.gear_ratio = 10.0;
    g.pitch.starts_near_zero = true;

    YAML::Node doc;
    try {
        doc = YAML::Load(yaml);
    } catch (const YAML::Exception& e) {
        Fail(e.what());
    }
    Section root(doc, "");

    {
        Section s = root.Sub("service");
        s.Get("name", c.service.name);
        s.Get("loan_socket", c.service.loan_socket);
        s.Get("state_dir", c.service.state_dir);
        s.Get("network_control", c.service.network_control);
        s.Done();
    }
    {
        Section s = root.Sub("motion");
        s.Choice("driver", c.motion.driver, {"moteus", "sim", "none"});
        ReadAxis(s.Sub("yaw"), g.yaw);
        ReadAxis(s.Sub("pitch"), g.pitch);
        if (g.yaw.motor_id == g.pitch.motor_id) Fail("yaw and pitch have the same motor_id");
        s.Num("control_rate_hz", g.control_rate_hz, 100, 500);
        s.Num("watchdog_s", g.watchdog_timeout_s, 0.02, 0.2);
        s.Num("trip_margin_rev", g.trip_margin_rev, 0.001, 0.1);
        s.Num("soft_limit_margin_rev", g.soft_limit_margin_rev, 0.005, 0.1);
        s.Num("max_slip_rev", g.max_slip_rev, 0.02, 0.12);
        s.Num("aim_max_lead_rev", g.aim_max_lead_rev, 0.01, 0.2);
        s.Get("check_position", c.motion.check_position);
        s.Num("hold_entry_speed", g.hold_entry_speed, 0.001, 0.5);
        s.Num("lost_source_disarm_s", c.motion.lost_source_disarm_s, 0, 60);
        s.Num("retry_s", c.motion.retry_s, 0.1, 60);
        Section t = s.Sub("teleop");
        ReadStick(t.Sub("yaw"), c.motion.teleop.yaw);
        ReadStick(t.Sub("pitch"), c.motion.teleop.pitch);
        t.Num("fine_scale", c.motion.teleop.fine_scale, 0.01, 1);
        t.Done();
        s.Done();
    }
    {
        Section s = root.Sub("input");
        s.Get("ps4_enabled", c.input.ps4_enabled);
        s.Num("web_jog_timeout_ms", c.input.web_jog_timeout_ms, 100, 1000);
        s.Done();
    }
    {
        TriggerConfig& t = c.trigger;
        Section s = root.Sub("trigger");
        s.Choice("driver", t.driver, {"sysfs", "sim", "none"});
        s.Num("pwm_gpio", t.pwm_gpio, 12, 13);
        s.Num("dir_gpio", t.dir_gpio, -1, 27);
        if (t.dir_gpio == t.pwm_gpio) Fail("trigger.dir_gpio and pwm_gpio are the same");
        s.Num("frequency_hz", t.frequency_hz, 100, 50000);
        s.Num("min_duty", t.min_duty, 0, 0.8);
        s.Num("max_duty", t.max_duty, 0, 0.8);
        if (t.min_duty > t.max_duty) Fail("trigger.min_duty must not be above max_duty");
        s.Done();
    }
    {
        TrackConfig& t = c.track;
        Section s = root.Sub("track");
        s.Get("enabled", t.enabled);
        s.Num("max_fps", t.max_fps, 1, 500);
        s.Num("latency_ms", t.latency_ms, 0, 100);
        s.Num("max_speed", t.max_speed, 0.01, 2);
        s.Num("coast_ms", t.coast_ms, 0, 1000);
        s.Num("reacquire_ms", t.reacquire_ms, 0, 10000);
        s.Get("move_roi", t.move_roi);
        s.Done();
    }
    {
        CamerasConfig& k = c.cameras;
        Section s = root.Sub("cameras");
        s.Choice("driver", k.driver, {"basler", "sim", "none"});
        s.Get("autostart", k.autostart);
        s.Get("left_serial", k.left_serial);
        s.Get("right_serial", k.right_serial);
        if (!k.left_serial.empty() && k.left_serial == k.right_serial) Fail("cameras.left_serial and right_serial are the same");
        s.Get("pixel_format", k.pixel_format);
        s.Choice("sync", k.sync, {"auto", "cable", "software", "free"});
        s.Get("default_preset", k.default_preset);
        const YAML::Node presets = s.Raw("presets");
        if (presets.IsDefined()) {
            if (!presets.IsSequence()) Fail("cameras.presets must be a list");
            for (const auto& n : presets) {
                CameraPreset p;
                Section ps(n, "cameras.presets[]");
                ps.Get("name", p.name);
                if (p.name.empty()) Fail("a camera preset has no name");
                for (const auto& other : k.presets) if (other.name == p.name) Fail("duplicate camera preset " + p.name);
                ps.Num("width", p.width, 0, 20000);
                ps.Num("height", p.height, 0, 20000);
                ps.Num("exposure_us", p.exposure_us, 1, 10e6);
                ps.Num("gain_db", p.gain_db, -1, 48);
                ps.Num("frame_rate_hz", p.frame_rate_hz, 0, 10000);
                ps.Done();
                k.presets.push_back(p);
            }
        }
        if (k.presets.empty()) {
            k.presets = {{"full", 0, 0, 2000.0, -1.0, 0.0}, {"fast", 640, 480, 2000.0, -1.0, 0.0}};
        }
        bool found = false;
        for (const auto& p : k.presets) found |= p.name == k.default_preset;
        if (!found) Fail("cameras.default_preset '" + k.default_preset + "' is not in cameras.presets");
        s.Num("sim_count", k.sim_count, 0, 2);
        s.Num("hotplug_poll_s", k.hotplug_poll_s, 0.1, 60);
        s.Num("lens_mm", k.lens_mm, 0, 1000);
        s.Num("pixel_um", k.pixel_um, 0.5, 50);
        s.Num("view_fps", k.view_fps, 1, 60);
        s.Num("view_max_width", k.view_max_width, 0, 4096);
        s.Num("jpeg_quality", k.jpeg_quality, 10, 100);
        s.Get("snapshot_dir", k.snapshot_dir);
        s.Num("snapshot_min_free_mb", k.snapshot_min_free_mb, 0, 100000);
        s.Done();
    }
    {
        Section s = root.Sub("web");
        s.Get("enabled", c.web.enabled);
        s.Get("bind", c.web.bind);
        s.Num("port", c.web.port, 0, 65535);  // 0 = any free port (tests)
        s.Get("root", c.web.root);
        s.Done();
    }
    root.Done();

    c.web.root = Resolve(c.web.root, base_dir);
    c.cameras.snapshot_dir = Resolve(c.cameras.snapshot_dir, base_dir);
    c.service.state_dir = Resolve(c.service.state_dir, base_dir);
    if (!c.service.state_dir.empty()) {
        c.motion.position_file = c.service.state_dir + "/position";
        c.cameras.calibration_dir = c.service.state_dir + "/calibration";
    }
    c.service.loan_socket = Resolve(c.service.loan_socket, base_dir);
    return c;
}

Config LoadConfig(const std::string& path) {
    std::ifstream in(path);
    if (!in) Fail("cannot read " + path);
    std::stringstream ss;
    ss << in.rdbuf();
    const auto abs = std::filesystem::absolute(path);
    try {
        return ParseConfig(ss.str(), abs.parent_path().string());
    } catch (const std::runtime_error& e) {
        throw std::runtime_error(path + ": " + e.what());
    }
}

}  // namespace turret
