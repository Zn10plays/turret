#pragma once
// Tiny built-in web server for watching the cameras from a browser.
//
//   http://<pi-address>:8080/            page: live view(s), status, Snapshot button
//   http://<pi-address>:8080/stream/NAME MJPEG stream of camera NAME (e.g. right)
//   http://<pi-address>:8080/frame/NAME  latest single JPEG
//   http://<pi-address>:8080/api/status  JSON: camera names + app status
//   http://<pi-address>:8080/api/snapshot  asks the app for a snapshot
//
// Performance: Publish() is called for every camera frame (hundreds per
// second) but returns immediately unless someone is watching and it is time
// for the next view frame (max_fps). Only then is the image copied (scaled to
// max_width); JPEG encoding happens on the server's own thread. Camera
// buffers are never held, so full-rate grabbing is unaffected.
//
// No authentication: anyone on the network can view and take snapshots.

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>

#include "camera/camera.h"

namespace turret::stream {

struct WebViewConfig {
    int port = 8080;
    double max_fps = 15.0;   // view frame rate per camera
    int max_width = 1024;    // scale down wider images for the view (0 = never)
    int jpeg_quality = 80;   // 1..100
};

class WebView {
public:
    explicit WebView(WebViewConfig config = {});
    ~WebView();

    bool Start();  // binds the port; false if it can't
    void Stop();

    // Offer a camera frame (any thread, very cheap when not needed).
    void Publish(const camera::Frame& frame);

    // Called (on a server thread) when the page's Snapshot button is pressed.
    // Return a short message to show to the user.
    void OnSnapshotRequest(std::function<std::string()> handler);

    // JSON object describing the app (armed, positions, ...), shown on the
    // page. Set it from the control loop; it is just stored.
    void SetStatusJson(std::string json);

    int port() const { return config_.port; }

private:
    struct Latest {
        cv::Mat image;              // display-ready copy (8-bit gray/BGR)
        uint64_t frame_number = 0;
        uint64_t seq = 0;           // bumps on each new image
        std::chrono::steady_clock::time_point taken;
    };
    struct Jpeg {
        std::shared_ptr<const std::vector<uchar>> data;
        uint64_t seq = 0;
    };

    void AcceptLoop();
    void EncodeLoop();
    void HandleClient(int fd);
    void ServeStream(int fd, const std::string& camera);
    bool EncodeNow(const std::string& camera, Jpeg& out);
    std::string StatusJson();

    WebViewConfig config_;
    std::atomic<bool> running_{false};
    int listen_fd_ = -1;
    std::thread accept_thread_;
    std::thread encode_thread_;

    std::mutex mutex_;
    std::condition_variable cv_;
    std::map<std::string, Latest> latest_;  // raw view images, by camera
    std::map<std::string, Jpeg> jpegs_;     // encoded, by camera
    std::map<std::string, int> viewers_;    // open /stream connections, by camera
    std::string status_json_ = "{}";
    std::function<std::string()> snapshot_handler_;

    std::mutex clients_mutex_;
    std::set<int> client_fds_;
    std::atomic<int> active_clients_{0};
};

}  // namespace turret::stream
