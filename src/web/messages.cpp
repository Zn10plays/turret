#include "messages.h"

#include <boost/json.hpp>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <optional>

namespace turret::web {
namespace json = boost::json;
namespace {

using Type = ClientMessage::Type;

double Num(double v) { return std::isfinite(v) ? v : 0.0; }
json::string Str(const std::string& s) { return json::string(ValidUtf8(s)); }

std::optional<double> GetNumber(const json::value& v) {
    double d = 0;
    if (v.is_double()) d = v.get_double();
    else if (v.is_int64()) d = static_cast<double>(v.get_int64());
    else if (v.is_uint64()) d = static_cast<double>(v.get_uint64());
    else return std::nullopt;
    if (!std::isfinite(d)) return std::nullopt;
    return d;
}

// Reads fields of one message and remembers the first problem.
struct Fields {
    const json::object& o;
    std::string error;

    void Fail(std::string_view key, const char* want) {
        if (error.empty()) error = "'" + std::string(key) + "' must be " + want;
    }
    bool Bool(std::string_view key, bool required) {
        const json::value* v = o.if_contains(key);
        if (v && v->is_bool()) return v->get_bool();
        if (v || required) Fail(key, "true or false");
        return false;
    }
    double Number(std::string_view key) {
        const json::value* v = o.if_contains(key);
        const auto d = v ? GetNumber(*v) : std::nullopt;
        if (!d) Fail(key, "a number");
        return d.value_or(0);
    }
    std::string Text(std::string_view key) {
        const json::value* v = o.if_contains(key);
        if (v && v->is_string()) return std::string(v->get_string());
        Fail(key, "a string");
        return {};
    }
    std::string Camera() {
        const std::string s = Text("camera");
        if (s != "left" && s != "right") Fail("camera", "\"left\" or \"right\"");
        return s;
    }
    std::string PresetName() {
        const std::string s = Text("name");
        bool ok = !s.empty() && s.size() <= 64;
        for (char c : s) ok = ok && static_cast<unsigned char>(c) >= 0x20 && c != 0x7f;
        if (!ok) Fail("name", "1 to 64 printable characters");
        return s;
    }
};

void ParseSettings(const json::object& o, Fields* f, camera::CameraSettings* out) {
    const auto integer = [&](const json::key_value_pair& kv, double min, std::optional<int>* to) {
        const auto d = GetNumber(kv.value());
        if (d && *d == std::floor(*d) && *d >= min && *d <= 65535) *to = static_cast<int>(*d);
        else f->Fail(kv.key(), "a whole number in range");
    };
    const auto number = [&](const json::key_value_pair& kv, double min, std::optional<double>* to) {
        const auto d = GetNumber(kv.value());
        if (d && *d >= min && *d <= 1e9) *to = *d;
        else f->Fail(kv.key(), "a number in range");
    };
    for (const auto& kv : o) {
        const std::string_view k = kv.key();
        if (k == "width") integer(kv, 0, &out->width);
        else if (k == "height") integer(kv, 0, &out->height);
        else if (k == "offset_x") integer(kv, -1, &out->offset_x);
        else if (k == "offset_y") integer(kv, -1, &out->offset_y);
        else if (k == "exposure_us") number(kv, 0, &out->exposure_us);
        else if (k == "gain_db") number(kv, -100, &out->gain_db);
        else if (k == "frame_rate_hz") number(kv, 0, &out->frame_rate_hz);
        else if (k == "auto_exposure" && kv.value().is_bool()) out->auto_exposure = kv.value().get_bool();
        else if (k == "upside_down" && kv.value().is_bool()) out->upside_down = kv.value().get_bool();
        else if (k == "auto_exposure" || k == "upside_down") f->Fail(k, "true or false");
        else if (f->error.empty()) f->error = "unknown camera setting";
    }
    if (o.empty() && f->error.empty()) f->error = "'settings' is empty";
}

json::object AxisJson(const AxisStatus& a) {
    return {{"online", a.online}, {"position", Num(a.position)}, {"velocity", Num(a.velocity)},
            {"torque", Num(a.torque)}, {"temperature", Num(a.temperature)}, {"voltage", Num(a.voltage)},
            {"command_velocity", Num(a.command_velocity)}, {"target", Num(a.target)},
            {"min", Num(a.min_rev)}, {"max", Num(a.max_rev)}, {"control", Str(a.control)},
            {"motor_mode", a.motor_mode}, {"motor_fault", a.motor_fault}};
}

json::object CameraJson(const CameraStatus& c) {
    return {{"name", Str(c.name)}, {"state", ToString(c.state)}, {"error", Str(c.error)},
            {"model", Str(c.model)}, {"serial", Str(c.serial)},
            {"sensor_width", c.sensor_width}, {"sensor_height", c.sensor_height},
            {"roi", {{"width", c.roi.width}, {"height", c.roi.height}, {"x", c.roi.offset_x}, {"y", c.roi.offset_y}}},
            {"exposure_us", Num(c.exposure_us)}, {"gain_db", Num(c.gain_db)}, {"auto_exposure", c.auto_exposure},
            {"upside_down", c.upside_down},
            {"fps", Num(c.fps)}, {"max_fps", Num(c.max_fps)}, {"frame_rate_limit", Num(c.frame_rate_limit)},
            {"frames", c.frames}, {"dropped", c.dropped}};
}

}  // namespace

bool ParseMessage(std::string_view text, ClientMessage* out, std::string* error) {
    static const std::map<std::string_view, Type> types = {
        {"disarm", Type::Disarm}, {"ping", Type::Ping}, {"acquire", Type::Acquire}, {"release", Type::Release},
        {"jog", Type::Jog}, {"arm", Type::Arm}, {"home", Type::Home}, {"goto", Type::Goto},
        {"confirm_position", Type::ConfirmPosition}, {"aim", Type::Aim}, {"trigger", Type::Trigger},
        {"track", Type::Track}, {"track_stop", Type::TrackStop}, {"crosshair", Type::Crosshair},
        {"calibrate", Type::Calibrate},
        {"stream", Type::Stream}, {"camera", Type::Camera}, {"preset", Type::Preset},
        {"preset_save", Type::PresetSave}, {"preset_delete", Type::PresetDelete},
        {"snapshot", Type::Snapshot}, {"hotspot", Type::Hotspot}};

    json::parse_options options;
    options.max_depth = 8;
    boost::system::error_code ec;
    const json::value root = json::parse(json::string_view(text.data(), text.size()), ec, {}, options);
    if (ec || !root.is_object()) { *error = "not a JSON object"; return false; }
    const json::object& o = root.get_object();

    const json::value* id = o.if_contains("id");
    const bool id_ok = !id || GetNumber(*id).has_value();
    if (id && id_ok) out->id = json::serialize(*id);

    const json::value* type = o.if_contains("type");
    const auto it = type && type->is_string() ? types.find(std::string_view(type->get_string())) : types.end();
    if (it == types.end()) { *error = "unknown message type"; return false; }
    out->type = it->second;
    if (out->type == Type::Disarm) return true;
    if (!id_ok) { *error = "'id' must be a number"; return false; }
    if (const json::value* t = o.if_contains("t")) {
        out->sent_ms = GetNumber(*t);
        if (!out->sent_ms) { *error = "'t' must be a number"; return false; }
    }

    Fields f{o, {}};
    switch (out->type) {
        case Type::Acquire: out->flag = f.Bool("force", false); break;
        case Type::Aim: out->yaw = f.Number("yaw"); out->pitch = f.Number("pitch"); break;
        case Type::Trigger: out->value = f.Number("value"); break;
        case Type::Track:
            out->flag = f.Bool("steer", true);
            if (o.contains("taken")) out->taken_ms = f.Number("taken");
            [[fallthrough]];
        case Type::Crosshair: out->name = f.Camera(); out->x = f.Number("x"); out->y = f.Number("y"); break;
        case Type::Calibrate:
            out->action = f.Text("action");
            if (out->action == "start") out->name = f.Camera();
            else if (out->action != "finish" && out->action != "cancel") f.Fail("action", "start, finish or cancel");
            break;
        case Type::Jog: out->flag = f.Bool("fine", false); [[fallthrough]];
        case Type::Goto:
        case Type::ConfirmPosition: out->yaw = f.Number("yaw"); out->pitch = f.Number("pitch"); break;
        case Type::Stream:
        case Type::Hotspot: out->flag = f.Bool("on", true); break;
        case Type::Preset:
        case Type::PresetSave:
        case Type::PresetDelete: out->name = f.PresetName(); break;
        case Type::Camera: {
            out->name = f.Text("camera");
            if (!out->name.empty() && out->name != "left" && out->name != "right")
                f.Fail("camera", "\"left\", \"right\" or \"\"");
            const json::value* s = o.if_contains("settings");
            if (s && s->is_object()) ParseSettings(s->get_object(), &f, &out->settings);
            else f.Fail("settings", "an object");
            break;
        }
        default: break;
    }
    *error = f.error;
    return f.error.empty();
}

StateParts StateJson(const SystemState& s, const NetworkStatus& n) {
    const MotionStatus& m = s.motion;
    const VisionStatus& v = s.vision;
    json::array presets, cameras, addresses;
    for (const auto& p : v.presets) presets.push_back(Str(p));
    for (const auto& c : v.cameras) cameras.push_back(CameraJson(c));
    for (const auto& a : n.addresses) addresses.push_back({{"interface", Str(a.interface)}, {"ip", Str(a.ip)}});

    const json::object motion = {
        {"state", ToString(m.state)}, {"fault", Str(m.fault)}, {"loaned_to", Str(m.loaned_to)},
        {"confirm_position", Str(m.confirm_position)}, {"simulated", m.simulated}, {"source", ToString(m.active_source)}, {"loop_hz", Num(m.loop_hz)},
        {"loop_worst_ms", Num(m.loop_worst_ms)}, {"overruns", m.overruns},
        {"yaw", AxisJson(m.yaw)}, {"pitch", AxisJson(m.pitch)},
        {"trigger", {{"driver", Str(m.trigger.driver)}, {"available", m.trigger.available},
                     {"error", Str(m.trigger.error)}, {"value", Num(m.trigger.value)},
                     {"duty", Num(m.trigger.duty)}, {"source", ToString(m.trigger.source)}}}};
    const TrackStatus& t = s.track;
    const json::object track = {
        {"enabled", t.enabled}, {"state", ToString(t.state)}, {"steering", t.steering},
        {"message", Str(t.message)}, {"camera", Str(t.camera)}, {"x", Num(t.x)}, {"y", Num(t.y)},
        {"width", Num(t.width)}, {"height", Num(t.height)}, {"confidence", Num(t.confidence)},
        {"yaw", Num(t.yaw)}, {"pitch", Num(t.pitch)}, {"fps", Num(t.fps)}, {"latency_ms", Num(t.latency_ms)}};
    json::array geometry;
    for (const CameraGeometry& g : s.calibration.cameras)
        geometry.push_back({{"camera", Str(g.camera)}, {"source", Str(g.source)}, {"fx", Num(g.fx)}, {"fy", Num(g.fy)},
                            {"crosshair_x", Num(g.crosshair_x)}, {"crosshair_y", Num(g.crosshair_y)},
                            {"mount_known", g.mount_known}, {"error_px", Num(g.error_px)}});
    const json::object calibration = {
        {"cameras", std::move(geometry)}, {"running", Str(s.calibration.running)}, {"samples", s.calibration.samples},
        {"yaw_range", Num(s.calibration.yaw_range)}, {"pitch_range", Num(s.calibration.pitch_range)},
        {"message", Str(s.calibration.message)}};
    const json::object ps4 = {{"enabled", s.ps4.enabled}, {"connected", s.ps4.connected}, {"device", Str(s.ps4.device)}};
    const json::object vision = {
        {"enabled", v.enabled}, {"simulated", v.simulated}, {"streaming", v.want_streaming},
        {"loaned_to", Str(v.loaned_to)}, {"mode", Str(v.mode)}, {"sync", Str(v.sync)},
        {"pair_hz", Num(v.pair_hz)}, {"skew_ms", Num(v.skew_ms)}, {"preset", Str(v.preset)},
        {"presets", std::move(presets)}, {"last_snapshot", Str(v.last_snapshot)}, {"cameras", std::move(cameras)}};
    const json::object network = {
        {"available", n.available}, {"mode", Str(n.mode)}, {"ssid", Str(n.ssid)}, {"signal", n.signal},
        {"addresses", std::move(addresses)}};

    StateParts out;
    const double now = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
    char made[32];
    std::snprintf(made, sizeof made, "%.1f", now);
    out.head = std::string("{\"type\":\"state\",\"t\":") + made + ",\"motion\":" + json::serialize(motion) + ",\"ps4\":" + json::serialize(ps4) +
               ",\"vision\":" + json::serialize(vision) + ",\"track\":" + json::serialize(track) +
               ",\"calibration\":" + json::serialize(calibration);
    out.tail = ",\"network\":" + json::serialize(network) + "}";
    return out;
}

std::string JoinState(const StateParts& parts, uint64_t holder, uint64_t client) {
    return parts.head + ",\"control\":{\"holder\":" + std::to_string(holder) +
           ",\"yours\":" + (holder != 0 && holder == client ? "true}" : "false}") + parts.tail;
}

std::string HelloJson(uint64_t client, const std::string& service, const std::string& version) {
    return json::serialize(json::object{
        {"type", "hello"}, {"client", client}, {"service", Str(service)}, {"version", Str(version)}});
}

std::string ResultJson(const std::string& id, bool ok, const std::string& error) {
    return "{\"type\":\"result\",\"id\":" + id + ",\"ok\":" + (ok ? "true" : "false") +
           ",\"error\":" + json::serialize(Str(ok ? "" : error)) + "}";
}

std::string LogEntryJson(const LogEntry& e) {
    return json::serialize(json::object{
        {"seq", e.seq}, {"unix_ms", e.unix_ms}, {"level", ToString(e.level)},
        {"module", Str(e.module)}, {"text", Str(e.text.substr(0, 2000))}});
}

std::string SnapshotsJson(const std::vector<SnapshotInfo>& list) {
    json::array a;
    for (const auto& s : list) a.push_back({{"name", Str(s.name)}, {"bytes", s.bytes}, {"unix_ms", s.unix_ms}});
    return json::serialize(a);
}

std::string StatusJson(bool ok, const std::string& error) {
    return json::serialize(json::object{{"ok", ok}, {"error", Str(error)}});
}

}  // namespace turret::web
