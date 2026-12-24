// Basler bring-up / benchmarking tool.
//
//   camera_probe                         list cameras
//   camera_probe --index 0 --roi 640x480 --seconds 5
//   camera_probe --serial 40123456 --roi 320x240 --bin 2 --exposure 500
//   camera_probe --index 0 --sweep       max fps for a set of ROI sizes
//   camera_probe --stereo --roi 640x480 --sync master|software|external|free
//   camera_probe ... --set SensorReadoutMode=Fast --set Gain=6
//   camera_probe ... --format Mono8 --fps 100 (cap rate) --latest

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>

#include "turret/camera/basler_camera.h"
#include "turret/camera/stereo_rig.h"

using namespace turret::camera;

namespace {

bool ParseRoi(const std::string& s, Roi& roi) {
    return std::sscanf(s.c_str(), "%dx%d", &roi.width, &roi.height) == 2;
}

void Usage() {
    std::cout << "usage: camera_probe [--serial S | --index N] [--roi WxH] [--offset X,Y]\n"
                 "                    [--bin N] [--exposure US] [--fps HZ] [--format PF]\n"
                 "                    [--seconds N] [--sweep] [--latest] [--set Name=Value]...\n"
                 "                    [--stereo [--sync master|software|external|free]]\n";
}

void RunSingle(CameraConfig cfg, double seconds) {
    BaslerCamera cam(cfg);
    if (!cam.Open() || !cam.Configure(cfg)) return;

    std::atomic<uint64_t> frames{0};
    std::atomic<uint64_t> last_number{0}, gaps{0};
    cam.Start([&](const Frame& f) {
        const uint64_t prev = last_number.exchange(f.frame_number);
        if (frames++ > 0 && f.frame_number > prev + 1) gaps += f.frame_number - prev - 1;
    });
    const auto t0 = std::chrono::steady_clock::now();
    std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
    cam.Stop();
    const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::cout << "received " << frames << " frames in " << elapsed << " s = "
              << frames / elapsed << " fps (camera reports max " << cam.ResultingFrameRate()
              << ", skipped frame numbers " << gaps << ")\n";
}

void RunSweep(CameraConfig cfg) {
    BaslerCamera cam(cfg);
    if (!cam.Open() || !cam.Configure(cfg)) return;
    const int full_w = cam.SensorWidth(), full_h = cam.SensorHeight();
    std::cout << "sensor " << full_w << "x" << full_h << " (bin " << cfg.binning_h << "x"
              << cfg.binning_v << ")\n";
    const double fractions[] = {1.0, 0.75, 0.5, 0.25, 0.125, 0.0625};
    for (double f : fractions) {
        Roi roi{static_cast<int>(full_w * f), static_cast<int>(full_h * f), -1, -1};
        if (roi.width < 16 || roi.height < 16) continue;
        if (!cam.SetRoi(roi)) continue;
        std::printf("  ROI %5d x %-5d -> %8.1f fps max\n", roi.width, roi.height,
                    cam.ResultingFrameRate());
    }
    std::cout << "(height usually matters most: sensor read-out time scales with rows)\n";
}

void RunStereo(StereoConfig cfg, double seconds) {
    auto rig = StereoRig::CreateBasler(cfg);
    if (!rig->Open()) return;
    double max_skew = 0.0;
    rig->Start([&](const StereoFrame& p) { if (p.skew_ms > max_skew) max_skew = p.skew_ms; });
    std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
    const auto s = rig->stats();
    rig->Close();
    std::cout << "pairs " << s.pairs << " (" << s.pairs / seconds << " Hz avg, " << s.pair_rate_hz
              << " Hz last window), dropped L " << s.dropped_left << " R " << s.dropped_right
              << ", max arrival skew " << max_skew << " ms\n";
}

}  // namespace

int main(int argc, char** argv) {
    if (!BaslerCamera::Available()) {
        std::cerr << "camera_probe was built without the pylon SDK. Install pylon "
                     "(https://www.baslerweb.com/en/software/pylon/) and re-run cmake.\n";
        return 1;
    }

    CameraConfig cfg;
    cfg.name = "probe";
    double seconds = 5.0;
    bool sweep = false, stereo = false, any_selection = false;
    StereoSync sync = StereoSync::MasterSlave;

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) { Usage(); std::exit(2); }
            return argv[++i];
        };
        if (a == "--serial") { cfg.serial = next(); any_selection = true; }
        else if (a == "--index") { cfg.device_index = std::stoi(next()); any_selection = true; }
        else if (a == "--roi") { if (!ParseRoi(next(), cfg.roi)) { Usage(); return 2; } }
        else if (a == "--offset") { std::sscanf(next().c_str(), "%d,%d", &cfg.roi.offset_x, &cfg.roi.offset_y); }
        else if (a == "--bin") { cfg.binning_h = cfg.binning_v = std::stoi(next()); }
        else if (a == "--exposure") { cfg.exposure_us = std::stod(next()); }
        else if (a == "--fps") { cfg.frame_rate_hz = std::stod(next()); }
        else if (a == "--format") { cfg.pixel_format = next(); }
        else if (a == "--seconds") { seconds = std::stod(next()); }
        else if (a == "--latest") { cfg.latest_image_only = true; }
        else if (a == "--sweep") { sweep = true; any_selection = true; }
        else if (a == "--stereo") { stereo = true; any_selection = true; }
        else if (a == "--set") {
            const std::string kv = next();
            const auto eq = kv.find('=');
            if (eq == std::string::npos) { Usage(); return 2; }
            cfg.extra_params.emplace_back(kv.substr(0, eq), kv.substr(eq + 1));
        }
        else if (a == "--sync") {
            const std::string s = next();
            if (s == "master") sync = StereoSync::MasterSlave;
            else if (s == "software") sync = StereoSync::Software;
            else if (s == "external") sync = StereoSync::External;
            else if (s == "free") sync = StereoSync::FreeRun;
            else { Usage(); return 2; }
        }
        else { Usage(); return a == "--help" || a == "-h" ? 0 : 2; }
    }

    const auto devices = BaslerCamera::ListDevices();
    std::cout << devices.size() << " Basler camera(s):\n";
    for (size_t i = 0; i < devices.size(); ++i) {
        const auto& d = devices[i];
        std::cout << "  [" << i << "] " << d.model << "  s/n " << d.serial << "  "
                  << d.device_class << (d.user_name.empty() ? "" : "  '" + d.user_name + "'")
                  << "\n";
    }
    if (!any_selection) return 0;

    if (stereo) {
        StereoConfig sc;
        sc.sync = sync;
        sc.left = cfg;
        sc.left.name = "left";
        sc.left.serial.clear();
        sc.left.device_index = 0;
        sc.right = sc.left;
        sc.right.name = "right";
        sc.right.device_index = 1;
        RunStereo(sc, seconds);
    } else if (sweep) {
        RunSweep(cfg);
    } else {
        RunSingle(cfg, seconds);
    }
    return 0;
}
