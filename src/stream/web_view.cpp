#include "stream/web_view.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>
#include <iostream>
#include <sstream>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "stream/frame_convert.h"

namespace turret::stream {

namespace {

bool SendAll(int fd, const void* data, size_t len) {
    const char* p = static_cast<const char*>(data);
    while (len > 0) {
        const ssize_t n = ::send(fd, p, len, MSG_NOSIGNAL);
        if (n <= 0) return false;
        p += n;
        len -= static_cast<size_t>(n);
    }
    return true;
}

bool SendStr(int fd, const std::string& s) { return SendAll(fd, s.data(), s.size()); }

void SendResponse(int fd, const char* status, const char* type, const std::string& body) {
    std::ostringstream h;
    h << "HTTP/1.0 " << status << "\r\nContent-Type: " << type
      << "\r\nContent-Length: " << body.size()
      << "\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n";
    SendStr(fd, h.str()) && SendStr(fd, body);
}

std::string JsonEscape(const std::string& s) {
    std::string out;
    for (char c : s) {
        if (c == '"' || c == '\\') { out += '\\'; out += c; }
        else if (c == '\n') out += "\\n";
        else if (static_cast<unsigned char>(c) >= 0x20) out += c;
    }
    return out;
}

const char* kPage = R"HTML(<!DOCTYPE html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Turret cameras</title>
<style>
 body{margin:0;background:#111;color:#ddd;font:14px system-ui,sans-serif}
 header{display:flex;gap:12px;align-items:center;padding:8px 12px;background:#1b1b1b;flex-wrap:wrap}
 h1{font-size:16px;margin:0 8px 0 0}
 button{background:#2d6cdf;color:#fff;border:0;border-radius:4px;padding:6px 14px;font-size:14px;cursor:pointer}
 button:disabled{background:#444}
 #msg{color:#9c9}
 #status{font-family:ui-monospace,monospace;color:#aaa;white-space:pre}
 #cams{display:flex;gap:8px;padding:8px;flex-wrap:wrap}
 figure{margin:0;flex:1 1 480px}
 figcaption{padding:2px 0;color:#888}
 img{width:100%;background:#000;image-rendering:pixelated}
 .none{padding:40px;color:#888}
</style></head><body>
<header><h1>Turret cameras</h1>
 <button id="snap">Snapshot</button><span id="msg"></span></header>
<div id="status">connecting...</div>
<div id="cams"><div class="none">No camera frames yet. Is the camera streaming? (Square on the controller)</div></div>
<script>
let shown = "";
function fmt(o){ return Object.entries(o).map(([k,v])=>k+": "+(typeof v=="number"?v.toFixed(3):v)).join("   "); }
async function poll(){
  try{
    const r = await fetch("/api/status"); const s = await r.json();
    document.getElementById("status").textContent = fmt(s.app || {});
    const names = (s.cameras||[]).join(",");
    if(names !== shown){
      shown = names; const c = document.getElementById("cams"); c.innerHTML = "";
      if(!s.cameras.length){ c.innerHTML = '<div class="none">No camera frames yet. Is the camera streaming? (Square on the controller)</div>'; }
      for(const n of s.cameras){
        c.insertAdjacentHTML("beforeend",
          `<figure><figcaption>${n}</figcaption><img src="/stream/${n}" alt="${n}"></figure>`);
      }
    }
  }catch(e){ document.getElementById("status").textContent = "disconnected - is turret running?"; }
}
document.getElementById("snap").onclick = async ()=>{
  const b = document.getElementById("snap"); b.disabled = true;
  try{ const r = await fetch("/api/snapshot"); document.getElementById("msg").textContent = await r.text(); }
  catch(e){ document.getElementById("msg").textContent = "failed"; }
  b.disabled = false;
};
poll(); setInterval(poll, 1000);
</script></body></html>
)HTML";

}  // namespace

WebView::WebView(WebViewConfig config) : config_(config) {}

WebView::~WebView() { Stop(); }

bool WebView::Start() {
    if (running_) return true;
    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd_ < 0) return false;
    int one = 1;
    ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(static_cast<uint16_t>(config_.port));
    if (::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 ||
        ::listen(listen_fd_, 8) < 0) {
        std::cerr << "[WebView] cannot listen on port " << config_.port << ": "
                  << std::strerror(errno) << "\n";
        ::close(listen_fd_);
        listen_fd_ = -1;
        return false;
    }
    running_ = true;
    accept_thread_ = std::thread(&WebView::AcceptLoop, this);
    encode_thread_ = std::thread(&WebView::EncodeLoop, this);
    std::cout << "[WebView] open http://<pi-address>:" << config_.port << "/ in a browser\n";
    return true;
}

void WebView::Stop() {
    if (!running_.exchange(false)) return;
    cv_.notify_all();
    if (listen_fd_ >= 0) {
        ::shutdown(listen_fd_, SHUT_RDWR);
    }
    if (accept_thread_.joinable()) accept_thread_.join();
    if (encode_thread_.joinable()) encode_thread_.join();
    if (listen_fd_ >= 0) { ::close(listen_fd_); listen_fd_ = -1; }

    // Unblock and wait for client threads (they are detached).
    {
        std::lock_guard<std::mutex> lock(clients_mutex_);
        for (int fd : client_fds_) ::shutdown(fd, SHUT_RDWR);
    }
    for (int i = 0; i < 200 && active_clients_ > 0; ++i) {
        cv_.notify_all();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

void WebView::OnSnapshotRequest(std::function<std::string()> handler) {
    std::lock_guard<std::mutex> lock(mutex_);
    snapshot_handler_ = std::move(handler);
}

void WebView::SetStatusJson(std::string json) {
    std::lock_guard<std::mutex> lock(mutex_);
    status_json_ = std::move(json);
}

// ---------------------------------------------------------------------
// Frames in
// ---------------------------------------------------------------------

void WebView::Publish(const camera::Frame& f) {
    if (!running_) return;
    const auto now = std::chrono::steady_clock::now();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        Latest& l = latest_[f.camera_name];
        const bool watched = viewers_[f.camera_name] > 0;
        // Unwatched: refresh about once a second (for /frame and the page's
        // camera list). Watched: at max_fps.
        const auto interval = watched
            ? std::chrono::duration<double>(1.0 / config_.max_fps)
            : std::chrono::duration<double>(1.0);
        if (l.seq != 0 && now - l.taken < interval) return;
        l.taken = now;  // reserve this slot; convert outside the lock
    }

    cv::Mat img = FrameToDisplay(f);
    if (img.empty()) return;
    if (config_.max_width > 0 && img.cols > config_.max_width) {
        const double s = static_cast<double>(config_.max_width) / img.cols;
        cv::resize(img, img, cv::Size(), s, s, cv::INTER_AREA);
    }
    // Small caption: camera, frame number, size.
    std::ostringstream cap;
    cap << f.camera_name << "  f" << f.frame_number << "  " << f.width << "x" << f.height;
    const cv::Point org(8, 22);
    cv::putText(img, cap.str(), org, cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar::all(0), 3, cv::LINE_AA);
    cv::putText(img, cap.str(), org, cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar::all(255), 1, cv::LINE_AA);

    {
        std::lock_guard<std::mutex> lock(mutex_);
        Latest& l = latest_[f.camera_name];
        l.image = std::move(img);
        l.frame_number = f.frame_number;
        ++l.seq;
    }
    cv_.notify_all();
}

// ---------------------------------------------------------------------
// Encoding
// ---------------------------------------------------------------------

bool WebView::EncodeNow(const std::string& camera, Jpeg& out) {
    cv::Mat img;
    uint64_t seq = 0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = latest_.find(camera);
        if (it == latest_.end() || it->second.image.empty()) return false;
        auto j = jpegs_.find(camera);
        if (j != jpegs_.end() && j->second.seq == it->second.seq) {
            out = j->second;  // already encoded
            return true;
        }
        img = it->second.image;  // shared, read-only
        seq = it->second.seq;
    }
    auto buf = std::make_shared<std::vector<uchar>>();
    if (!cv::imencode(".jpg", img, *buf, {cv::IMWRITE_JPEG_QUALITY, config_.jpeg_quality})) {
        return false;
    }
    out = {buf, seq};
    {
        std::lock_guard<std::mutex> lock(mutex_);
        jpegs_[camera] = out;
    }
    cv_.notify_all();
    return true;
}

void WebView::EncodeLoop() {
    while (running_) {
        std::vector<std::string> todo;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            cv_.wait_for(lock, std::chrono::milliseconds(200), [&] {
                if (!running_) return true;
                for (const auto& [name, l] : latest_) {
                    auto j = jpegs_.find(name);
                    const uint64_t done = j == jpegs_.end() ? 0 : j->second.seq;
                    if (viewers_[name] > 0 && l.seq > done) return true;
                }
                return false;
            });
            if (!running_) return;
            for (const auto& [name, l] : latest_) {
                auto j = jpegs_.find(name);
                const uint64_t done = j == jpegs_.end() ? 0 : j->second.seq;
                if (viewers_[name] > 0 && l.seq > done) todo.push_back(name);
            }
        }
        for (const auto& name : todo) {
            Jpeg j;
            EncodeNow(name, j);
        }
    }
}

// ---------------------------------------------------------------------
// HTTP
// ---------------------------------------------------------------------

void WebView::AcceptLoop() {
    while (running_) {
        pollfd p{listen_fd_, POLLIN, 0};
        if (::poll(&p, 1, 200) <= 0) continue;
        const int fd = ::accept(listen_fd_, nullptr, nullptr);
        if (fd < 0) continue;

        timeval tv{2, 0};
        ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        {
            std::lock_guard<std::mutex> lock(clients_mutex_);
            client_fds_.insert(fd);
        }
        ++active_clients_;
        std::thread([this, fd] {
            HandleClient(fd);
            {
                std::lock_guard<std::mutex> lock(clients_mutex_);
                client_fds_.erase(fd);
            }
            ::close(fd);
            --active_clients_;
        }).detach();
    }
}

std::string WebView::StatusJson() {
    std::lock_guard<std::mutex> lock(mutex_);
    std::ostringstream os;
    os << "{\"cameras\":[";
    bool first = true;
    for (const auto& [name, l] : latest_) {
        if (l.seq == 0) continue;
        os << (first ? "" : ",") << "\"" << JsonEscape(name) << "\"";
        first = false;
    }
    os << "],\"app\":" << status_json_ << "}";
    return os.str();
}

void WebView::HandleClient(int fd) {
    char buf[4096];
    std::string req;
    while (req.find("\r\n\r\n") == std::string::npos && req.size() < sizeof(buf)) {
        const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
        if (n <= 0) return;
        req.append(buf, static_cast<size_t>(n));
    }
    // "GET /path?query HTTP/1.1"
    std::istringstream line(req.substr(0, req.find("\r\n")));
    std::string method, path;
    line >> method >> path;
    path = path.substr(0, path.find('?'));
    if (method != "GET") {
        SendResponse(fd, "405 Method Not Allowed", "text/plain", "GET only\n");
        return;
    }

    if (path == "/" || path == "/index.html") {
        SendResponse(fd, "200 OK", "text/html; charset=utf-8", kPage);
    } else if (path == "/api/status") {
        SendResponse(fd, "200 OK", "application/json", StatusJson());
    } else if (path == "/api/snapshot") {
        std::function<std::string()> handler;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            handler = snapshot_handler_;
        }
        SendResponse(fd, "200 OK", "text/plain; charset=utf-8",
                     handler ? handler() : std::string("snapshots not available"));
    } else if (path.rfind("/stream/", 0) == 0) {
        ServeStream(fd, path.substr(8));
    } else if (path.rfind("/frame/", 0) == 0) {
        Jpeg j;
        if (EncodeNow(path.substr(7), j)) {
            SendResponse(fd, "200 OK", "image/jpeg", std::string(j.data->begin(), j.data->end()));
        } else {
            SendResponse(fd, "404 Not Found", "text/plain", "no frame for that camera\n");
        }
    } else {
        SendResponse(fd, "404 Not Found", "text/plain", "not found\n");
    }
}

void WebView::ServeStream(int fd, const std::string& camera) {
    if (!SendStr(fd, "HTTP/1.0 200 OK\r\nCache-Control: no-cache\r\nConnection: close\r\n"
                     "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n")) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        ++viewers_[camera];
    }
    uint64_t sent = 0;
    while (running_) {
        Jpeg j;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            cv_.wait_for(lock, std::chrono::seconds(1), [&] {
                auto it = jpegs_.find(camera);
                return !running_ || (it != jpegs_.end() && it->second.seq > sent);
            });
            if (!running_) break;
            auto it = jpegs_.find(camera);
            if (it == jpegs_.end() || it->second.seq <= sent) continue;
            j = it->second;
        }
        sent = j.seq;
        std::ostringstream h;
        h << "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " << j.data->size() << "\r\n\r\n";
        if (!SendStr(fd, h.str()) || !SendAll(fd, j.data->data(), j.data->size()) ||
            !SendStr(fd, "\r\n")) {
            break;  // browser went away
        }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    --viewers_[camera];
}

}  // namespace turret::stream
