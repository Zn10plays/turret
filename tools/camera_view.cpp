// Camera-only browser view: the Basler camera(s) + web page + snapshots,
// without the gimbal, controller or root. Handy for focusing, checking
// exposure, and testing the stream.
//
//   ./camera_view                 then open http://<pi-address>:8080/
//   ./camera_view --roi 640x480 --exposure 1000 --port 8081
//
// Uses the same Constants::Stereo / Constants::Stream settings as turret.
// Snapshots: the page's button. Ctrl-C to quit.

#include <atomic>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>

#include "camera/vision.h"
#include "constants.h"
#include "stream/snapshot_writer.h"
#include "stream/web_view.h"

namespace {
std::atomic<bool> g_running{true};
void HandleSignal(int) { g_running = false; }
}  // namespace

int main(int argc, char** argv) {
    namespace St = Constants::Stereo;
    namespace S = Constants::Stream;
    using namespace turret;

    camera::StereoConfig cfg;
    cfg.left.name = "left";
    cfg.left.serial = St::LEFT_SERIAL;
    cfg.left.pixel_format = St::PIXEL_FORMAT;
    cfg.left.roi = {St::ROI_WIDTH, St::ROI_HEIGHT, -1, -1};
    cfg.left.exposure_us = St::EXPOSURE_US;
    int port = S::WEB_PORT;

    for (int i = 1; i + 1 < argc; i += 2) {
        const std::string a = argv[i];
        if (a == "--roi") std::sscanf(argv[i + 1], "%dx%d", &cfg.left.roi.width, &cfg.left.roi.height);
        else if (a == "--exposure") cfg.left.exposure_us = std::stod(argv[i + 1]);
        else if (a == "--port") port = std::stoi(argv[i + 1]);
        else { std::cerr << "usage: camera_view [--roi WxH] [--exposure US] [--port N]\n"; return 2; }
    }
    cfg.right = cfg.left;
    cfg.right.name = "right";
    cfg.right.serial = St::RIGHT_SERIAL;

    std::signal(SIGINT, HandleSignal);
    std::signal(SIGTERM, HandleSignal);

    stream::WebView web({port, S::VIEW_MAX_FPS, S::VIEW_MAX_WIDTH, S::JPEG_QUALITY});
    if (!web.Start()) return 1;
    stream::SnapshotWriter snapshots(S::SNAPSHOT_DIR);
    std::atomic<bool> pending{false};

    auto vision = camera::Vision::Open(cfg);
    if (!vision) return 1;
    web.OnSnapshotRequest([&] {
        pending = true;
        return std::string("snapshot requested -> ") + S::SNAPSHOT_DIR;
    });
    vision->Start(
        [&](const camera::StereoFrame& p) {
            web.Publish(p.left);
            web.Publish(p.right);
            if (pending.exchange(false)) snapshots.Save({p.left, p.right});
        },
        [&](camera::CameraRole, const camera::Frame& f) {
            web.Publish(f);
            if (pending.exchange(false)) snapshots.Save({f});
        });

    while (g_running) {
        char js[160];
        std::snprintf(js, sizeof js, "{\"camera\":\"%s\",\"camera_fps\":%.1f}",
                      camera::ToString(vision->mode()), vision->rate_hz());
        web.SetStatusJson(js);
        std::cout << "\r" << camera::ToString(vision->mode()) << " " << vision->rate_hz()
                  << " fps   " << std::flush;
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
    }
    std::cout << "\n";
    vision->Close();
    web.Stop();
    return 0;
}
