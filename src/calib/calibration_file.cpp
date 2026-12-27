#include "turret/calib/calibration_file.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

#include "turret/core/atomic_file.h"

namespace turret {
namespace {

constexpr uintmax_t kMaxFileBytes = 64 * 1024;

double Number(const YAML::Node& n, const std::string& name, double lo, double hi) {
    double v = 0;
    try {
        v = n.as<double>();
    } catch (const YAML::Exception&) {
        throw std::runtime_error(name + " is not a number");
    }
    if (!(v >= lo && v <= hi)) {
        char text[160];
        std::snprintf(text, sizeof text, "%s is %g, must be between %g and %g", name.c_str(), v, lo, hi);
        throw std::runtime_error(text);
    }
    return v;
}

std::string Text(const YAML::Node& n) { return n && n.IsScalar() ? n.Scalar() : ""; }

void CheckMap(const YAML::Node& n, const std::string& name, std::initializer_list<const char*> known,
              std::vector<std::string>* problems) {
    if (!n.IsMap()) throw std::runtime_error(name + " must be a list of `key: value`");
    for (const auto& kv : n) {
        const std::string key = Text(kv.first);
        if (std::find(known.begin(), known.end(), key) == known.end())
            problems->push_back("unknown key '" + key + "' in " + name + ", ignored");
    }
}

LensCalibration ReadLens(const YAML::Node& n, std::vector<std::string>* problems) {
    CheckMap(n, "lens", {"fx", "fy", "cx", "cy", "distortion", "source", "error_px", "date"}, problems);
    LensCalibration l;
    if (!n["fx"]) throw std::runtime_error("lens: fx is missing");
    l.fx = l.fy = Number(n["fx"], "lens: fx", 50, 1e6);
    if (n["fy"]) l.fy = Number(n["fy"], "lens: fy", 50, 1e6);
    if (n["cx"]) l.cx = Number(n["cx"], "lens: cx", 0, 1e5);
    if (n["cy"]) l.cy = Number(n["cy"], "lens: cy", 0, 1e5);
    if (const YAML::Node d = n["distortion"]) {
        if (!d.IsSequence() || d.size() > l.distortion.size())
            throw std::runtime_error("lens: distortion must be a list of up to 5 numbers: k1, k2, p1, p2, k3");
        for (size_t i = 0; i < d.size(); ++i) l.distortion[i] = Number(d[i], "lens: distortion", -1e4, 1e4);
    }
    if (n["source"]) {
        const std::string s = Text(n["source"]);
        if (s == "board" || s == "motion") l.source = s;
        else problems->push_back("lens: source is '" + s + "', must be board or motion; taken as board");
    }
    if (n["error_px"]) l.error_px = Number(n["error_px"], "lens: error_px", 0, 1e4);
    l.date = Text(n["date"]);
    return l;
}

MountCalibration ReadMount(const YAML::Node& n, std::vector<std::string>* problems) {
    CheckMap(n, "mount", {"yaw", "pitch", "roll", "date"}, problems);
    MountCalibration m;
    if (n["yaw"]) m.yaw = Number(n["yaw"], "mount: yaw (degrees)", -180, 180);
    if (n["pitch"]) m.pitch = Number(n["pitch"], "mount: pitch (degrees)", -180, 180);
    if (n["roll"]) m.roll = Number(n["roll"], "mount: roll (degrees)", -180, 180);
    m.date = Text(n["date"]);
    return m;
}

std::string Format(const char* format, double v) {
    char text[64];
    std::snprintf(text, sizeof text, format, v);
    return text;
}

std::string ToYaml(const StoredCalibration& c) {
    YAML::Emitter serial;
    serial << YAML::DoubleQuoted << c.serial;
    std::string y =
        "# Calibration of one camera. May be edited while turretd runs: it takes over\n"
        "# changes, and rewrites the file when it has news of its own (your comments go).\n"
        "# All positions are full sensor pixels, whatever part of the picture is used.\n"
        "serial: " + std::string(serial.c_str()) + "\n";
    if (c.upside_down) y += "upside_down: true   # mounted so; positions are those in the picture turned upright\n";
    if (c.width > 0) y += "sensor: {width: " + std::to_string(c.width) + ", height: " + std::to_string(c.height) + "}\n";
    if (const auto& l = c.lens) {
        y += "lens:\n  fx: " + Format("%.3f", l->fx) + "\n  fy: " + Format("%.3f", l->fy) + "\n";
        if (l->cx) y += "  cx: " + Format("%.3f", *l->cx) + "\n";
        if (l->cy) y += "  cy: " + Format("%.3f", *l->cy) + "\n";
        y += "  distortion: [";
        for (size_t i = 0; i < l->distortion.size(); ++i) y += (i ? ", " : "") + Format("%.8g", l->distortion[i]);
        y += "]   # k1 k2 p1 p2 k3, as in OpenCV\n  source: " + l->source + "   # board / motion\n";
        if (l->error_px > 0) y += "  error_px: " + Format("%.3f", l->error_px) + "\n";
        if (!l->date.empty()) y += "  date: \"" + l->date + "\"\n";
    }
    if (const auto& m = c.mount) {
        y += "mount:   # tilt of the camera on the head, degrees: right, up, clockwise\n  yaw: " +
             Format("%.4f", m->yaw) + "\n  pitch: " + Format("%.4f", m->pitch) + "\n  roll: " +
             Format("%.4f", m->roll) + "\n";
        if (!m->date.empty()) y += "  date: \"" + m->date + "\"\n";
    }
    if (c.crosshair)
        y += "crosshair: {x: " + Format("%.2f", c.crosshair->x) + ", y: " + Format("%.2f", c.crosshair->y) +
             "}   # where the launcher points\n";
    return y;
}

}  // namespace

std::string CalibrationPath(const std::string& dir, const std::string& serial) {
    if (dir.empty() || serial.empty()) return "";
    std::string name = serial;
    for (char& c : name)
        if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '-')) c = '_';
    return (std::filesystem::path(dir) / (name + ".yaml")).string();
}

StoredCalibration LoadCalibration(const std::string& path, std::vector<std::string>* problems) {
    StoredCalibration c;
    std::error_code ec;
    if (path.empty() || !std::filesystem::exists(path, ec)) return c;
    // Runs `read`; a mistake costs only the part it is in.
    const auto part = [&](const auto& read) {
        try {
            read();
        } catch (const std::exception& e) {
            problems->push_back(e.what());
        }
    };
    part([&] {
        if (std::filesystem::file_size(path) > kMaxFileBytes) throw std::runtime_error("the file is far too big");
        const YAML::Node doc = YAML::LoadFile(path);
        CheckMap(doc, "the file", {"serial", "upside_down", "sensor", "lens", "mount", "crosshair"}, problems);
        c.serial = Text(doc["serial"]);
        part([&] {
            const YAML::Node n = doc["upside_down"];
            if (n && !YAML::convert<bool>::decode(n, c.upside_down))
                throw std::runtime_error("upside_down must be true or false");
        });
        part([&] {
            const YAML::Node n = doc["sensor"];
            if (!n) return;
            CheckMap(n, "sensor", {"width", "height"}, problems);
            const int w = static_cast<int>(Number(n["width"], "sensor: width", 16, 20000));
            c.height = static_cast<int>(Number(n["height"], "sensor: height", 16, 20000));
            c.width = w;
        });
        part([&] { if (doc["lens"]) c.lens = ReadLens(doc["lens"], problems); });
        part([&] { if (doc["mount"]) c.mount = ReadMount(doc["mount"], problems); });
        part([&] {
            const YAML::Node n = doc["crosshair"];
            if (!n) return;
            CheckMap(n, "crosshair", {"x", "y"}, problems);
            c.crosshair = Pixel{Number(n["x"], "crosshair: x", 0, 20000), Number(n["y"], "crosshair: y", 0, 20000)};
        });
    });
    return c;
}

bool SaveCalibration(const std::string& path, const StoredCalibration& c, std::string* error) {
    const std::string text = ToYaml(c);
    std::vector<std::string> mistakes;
    LoadCalibration(path, &mistakes);
    std::error_code ec;
    if (!mistakes.empty())
        std::filesystem::copy_file(path, path + ".bad", std::filesystem::copy_options::overwrite_existing, ec);

    std::string why;
    if (WriteFileAtomic(path, text, &why)) return true;
    *error = "cannot write " + path + ": " + why;
    return false;
}

CameraModel ApplyCalibration(CameraModel m, const StoredCalibration& c, std::vector<std::string>* problems) {
    if (c.mount) {
        m.mount_yaw = c.mount->yaw;
        m.mount_pitch = c.mount->pitch;
        m.mount_roll = c.mount->roll;
        m.mount_known = true;
    }
    if (c.width > 0 && (c.width != m.width || c.height != m.height)) {
        if (c.lens || c.crosshair)
            problems->push_back("made for a " + std::to_string(c.width) + "x" + std::to_string(c.height) +
                                " sensor, but this camera has " + std::to_string(m.width) + "x" +
                                std::to_string(m.height) + ": lens and crosshair not used");
        return m;
    }
    if (c.lens) {
        CameraModel with = m;
        with.fx = c.lens->fx;
        with.fy = c.lens->fy;
        with.cx = c.lens->cx.value_or((m.width - 1) / 2.0);
        with.cy = c.lens->cy.value_or((m.height - 1) / 2.0);
        with.distortion = c.lens->distortion;
        with.source = c.lens->source;
        with.error_px = c.lens->error_px;
        if (with.cx > m.width || with.cy > m.height)
            problems->push_back("lens: cx, cy is outside the sensor: lens not used");
        else if (!LensIsUsable(with))
            problems->push_back("lens: these numbers cannot describe the whole picture (is the distortion in the "
                                "order k1, k2, p1, p2, k3?): lens not used");
        else m = with;
    }
    if (c.crosshair) {
        if (c.crosshair->x <= m.width - 1 && c.crosshair->y <= m.height - 1) m.crosshair = *c.crosshair;
        else problems->push_back("crosshair: outside the sensor, not used");
    }
    return m;
}

void TurnCalibration(StoredCalibration* c, int width, int height) {
    c->upside_down = !c->upside_down;
    if (c->width > 0) { width = c->width; height = c->height; }
    if (auto& l = c->lens) {
        if (l->cx) l->cx = width - 1 - *l->cx;
        if (l->cy) l->cy = height - 1 - *l->cy;
        l->distortion[2] = -l->distortion[2];
        l->distortion[3] = -l->distortion[3];
    }
    if (c->mount) c->mount->roll = std::remainder(c->mount->roll + 180, 360);
    if (c->crosshair) c->crosshair = Pixel{width - 1 - c->crosshair->x, height - 1 - c->crosshair->y};
}

std::string Today() {
    const std::time_t now = std::time(nullptr);
    std::tm t{};
    localtime_r(&now, &t);
    char text[16];
    std::strftime(text, sizeof text, "%Y-%m-%d", &t);
    return text;
}

}  // namespace turret
