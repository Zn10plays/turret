// How it is put together
//
// One "io" thread owns every socket and all control handling (jog, arm, stop).
// It never blocks: whatever might (files, cameras, network, video) runs on
// other threads, which hand their results back with Post(). So a disarm only
// ever waits for other quick, non-blocking work, and messages of one client are
// handled in the order they arrive.
//
//   io        sockets, WebSocket messages, HTTP routing
//   tick      10 Hz: copies the state, serialises it once for everybody
//   logs      writes our log lines and collects everybody's for the page. Apart
//             from tick because Log() blocks while stderr does.
//   cameras   CameraService calls, in order
//   network   NetworkControl calls, and caches its status
//   files     static files, snapshots
//   video     one thread per MJPEG viewer (VideoFeed::WaitNext blocks)

#include "turret/web/server.h"

#include <fcntl.h>
#include <netinet/tcp.h>
#include <unistd.h>

#include <atomic>
#include <boost/asio.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/websocket.hpp>
#include <deque>
#include <list>
#include <map>

#include "http_util.h"
#include "lateness.h"
#include "messages.h"
#include "turret/core/log.h"
#include "worker.h"

namespace turret::web {
namespace {

namespace net = boost::asio;
namespace beast = boost::beast;
namespace http = beast::http;
namespace websocket = beast::websocket;
using tcp = net::ip::tcp;
using Error = boost::system::error_code;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

// Connections doing something (page loads, WebSockets, video). Beyond this new
// requests get 503, except POST /api/stop.
constexpr size_t kMaxBusy = 48;
// All connections. The difference is room for stop requests: when it runs out,
// the oldest connection that has not sent its request yet is dropped.
constexpr size_t kMaxConnections = 64;
constexpr size_t kMaxVideo = 8;
// Browsers open about 6 connections per host, and streams never end: leave some
// for everything else, or a STOP sent by POST would wait inside the browser.
constexpr size_t kMaxVideoPerAddress = 4;
constexpr size_t kMaxVideoThreads = 12;  // includes cancelled ones about to end
constexpr size_t kMaxMessage = 16 * 1024;
constexpr size_t kMaxHeader = 16 * 1024;
constexpr size_t kFileChunk = 64 * 1024;
constexpr size_t kMaxLogs = 200;
constexpr size_t kMaxQueuedResults = 256;  // to a client that does not read
constexpr int kMaxClientJobs = 16;         // camera/network requests in flight
constexpr double kMessagesPerSecond = 200, kMessageBurst = 400;
constexpr auto kRequestTimeout = 5s;
constexpr auto kWriteTimeout = 10s;     // a client that takes nothing for this long
constexpr auto kIdleTimeout = 10s;      // WebSocket: not even a pong
constexpr auto kSilentTimeout = 2s;     // WebSocket: no message any more -> closed
constexpr double kMaxLateMs = 300;      // commands older than this are not obeyed
constexpr auto kStateEvery = 50ms;
constexpr auto kVideoSlice = 200ms;     // how often video threads look for "cancelled"
constexpr auto kFrameTimeout = 2s;      // GET /frame

struct File {
    int fd = -1;
    uint64_t left = 0;
    ~File() { if (fd >= 0) ::close(fd); }
};

// Reads the next chunk; empty on error or if the file got shorter.
std::string ReadChunk(File& f) {
    std::string out(static_cast<size_t>(std::min<uint64_t>(f.left, kFileChunk)), '\0');
    size_t got = 0;
    while (got < out.size()) {
        const ssize_t n = ::read(f.fd, &out[got], out.size() - got);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return {};
        got += static_cast<size_t>(n);
    }
    f.left -= got;
    return out;
}

struct Viewer {
    std::mutex m;
    std::condition_variable cv;
    bool cancelled = false;
    bool ready = false;  // the previous image was sent

    void Set(bool Viewer::*flag) {
        { std::lock_guard<std::mutex> l(m); this->*flag = true; }
        cv.notify_all();
    }
};

struct VideoThread {
    std::shared_ptr<Viewer> viewer = std::make_shared<Viewer>();
    std::atomic<bool> done{false};
    std::thread thread;
};

struct LogItem { uint64_t seq; std::string json; };

void SetUpSocket(tcp::socket& s) {
    Error ec;
    s.set_option(tcp::no_delay(true), ec);
    // Small, so that a slow link delays video and state as little as possible
    // instead of showing what happened seconds ago.
    s.set_option(net::socket_base::send_buffer_size(128 * 1024), ec);
    // Child processes (nmcli) must not inherit it.
    ::fcntl(s.native_handle(), F_SETFD, FD_CLOEXEC);
    // Notices vanished viewers of a stream that has no images to send.
    s.set_option(net::socket_base::keep_alive(true), ec);
    const int idle = 5, interval = 5, count = 3;
    ::setsockopt(s.native_handle(), IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
    ::setsockopt(s.native_handle(), IPPROTO_TCP, TCP_KEEPINTVL, &interval, sizeof(interval));
    ::setsockopt(s.native_handle(), IPPROTO_TCP, TCP_KEEPCNT, &count, sizeof(count));
}

}  // namespace

struct Server::Impl {
    // Base of everything in `conns`. Used on the io thread only.
    struct Conn : std::enable_shared_from_this<Conn> {
        enum class Phase { Reading, Busy, Closing };
        Conn(Impl& i, uint64_t n) : impl(i), id(n) {}
        virtual ~Conn() = default;
        virtual void Check(Clock::time_point now) { if (now > deadline) Kill(); }
        void Kill() {
            if (dead) return;
            dead = true;
            const auto keep = shared_from_this();
            impl.conns.erase(id);
            OnKill();
        }
        virtual void OnKill() = 0;  // close the socket

        Impl& impl;
        const uint64_t id;
        Phase phase = Phase::Reading;
        Clock::time_point deadline = Clock::time_point::max();
        bool dead = false;
    };
    struct HttpConn;
    struct WsClient;

    Impl(const WebConfig& c, ServerDeps d) : config(c), deps(std::move(d)) {}

    bool Start(std::string* error);
    void Stop();

    // io thread
    void Accept();
    void Housekeeping();
    void OnTick(std::shared_ptr<const StateParts> parts);
    void OnLogs(std::vector<LogItem> added);
    void PumpAll();
    size_t BusyCount() const;
    uint64_t Holder() const { return deps.source ? deps.source->holder() : 0; }
    bool Disarm() {
        if (!deps.motion) return false;
        deps.motion->Push({MotionCommand::Type::Disarm, SourceId::Web, 0, 0});
        return true;
    }
    bool StartVideo(uint64_t conn, const std::string& camera, bool once, std::shared_ptr<Viewer>* viewer);
    void ReapVideo();
    // Logging writes to stderr, which can block: leave it to the logs thread.
    // Limited per message kind, so that nobody can flood the log.
    void Note(LogLevel level, const char* kind, const std::string& text);

    // other threads
    void Tick();
    void CollectLogs();
    void PollNetwork();
    void VideoLoop(VideoThread* self, uint64_t conn, std::string camera, bool once);
    template <typename T, typename F>
    void Post(uint64_t id, F f) {  // run f(T&) on the io thread if the connection still exists
        net::post(io, [this, id, f = std::move(f)]() mutable {
            const auto it = conns.find(id);
            if (it != conns.end()) f(static_cast<T&>(*it->second));
        });
    }

    const WebConfig config;
    const ServerDeps deps;
    std::mutex lifecycle;
    bool started = false, stopped = false;
    std::atomic<int> port{0};

    net::io_context io{1};
    tcp::acceptor acceptor{io};
    net::steady_timer timer{io};
    bool accept_paused = false;
    uint64_t next_id = 1;  // shared by HTTP and WebSocket, never reused
    std::map<uint64_t, std::shared_ptr<Conn>> conns;  // oldest first
    std::shared_ptr<const StateParts> state;
    std::deque<LogItem> logs;
    std::list<VideoThread> videos;

    struct NoteLimit { Clock::time_point since; int count = 0; };
    std::map<std::string, NoteLimit> note_limits;
    std::mutex notes_mutex;
    std::vector<std::pair<LogLevel, std::string>> notes;

    std::mutex network_mutex;
    NetworkStatus network;
    uint64_t last_log = 0;  // logs thread

    std::unique_ptr<Worker> tick_worker, log_worker, camera_worker, network_worker, file_worker;
    std::thread io_thread;
};

// ---------------------------------------------------------------------------
// HTTP: one request per connection, which keeps limits and timeouts simple.

struct Server::Impl::HttpConn : Conn {
    HttpConn(Impl& i, uint64_t n, tcp::socket s) : Conn(i, n), socket(std::move(s)) {
        parser.header_limit(kMaxHeader);
        Error ec;
        address = socket.remote_endpoint(ec).address();
        deadline = Clock::now() + kRequestTimeout;
    }
    std::shared_ptr<HttpConn> Self() { return std::static_pointer_cast<HttpConn>(shared_from_this()); }
    void OnKill() override {
        if (viewer) viewer->Set(&Viewer::cancelled);
        Error ec;
        socket.close(ec);
    }

    void Start() {
        // Only the header: no request has a body we need, so a stop acts at once.
        http::async_read_header(socket, buffer, parser, [self = Self()](Error ec, size_t) {
            if (!self->dead) self->OnRequest(ec);
        });
    }

    void OnRequest(Error ec);
    void Route(const std::string& path);
    void OnUpgrade();
    void ServeFile(const std::string& dir, const std::string& name, bool follow_links);
    void OnFile(std::shared_ptr<File> f, uint64_t size, const std::string& name, std::string chunk);
    void OnChunk(std::string chunk);
    void ServeVideo(const std::string& camera, bool once);
    void OnFrame(const camera::Jpeg& jpeg);
    void OnSingleFrame(const camera::Jpeg& jpeg);

    std::string Head(int status, const std::string& type, const std::string& extra) const;
    void Reply(int status, const std::string& type, const std::string& data, const std::string& extra = "");
    void Fail(int status, const std::string& text, const std::string& extra = "") {
        Reply(status, "application/json", StatusJson(false, text), extra);
    }
    template <typename Next>
    void Write(Next next);  // sends head, body, image and tail
    void Finish();
    void WatchPeer();

    tcp::socket socket;
    beast::flat_buffer buffer{kMaxHeader + 4096};
    http::request_parser<http::empty_body> parser;
    std::optional<Authority> host;
    net::ip::address address;
    bool head_only = false, watching = false;
    std::string head, body;
    std::shared_ptr<const std::vector<unsigned char>> image;
    std::string tail;
    std::array<char, 1024> scratch;
    std::shared_ptr<File> file;
    std::shared_ptr<Viewer> viewer;
    std::string video_key;   // page id + camera, if the page gave an id
};

std::string Server::Impl::HttpConn::Head(int status, const std::string& type, const std::string& extra) const {
    // Safari before 15.4 does not count ws: as 'self'; CSP has no IPv6 syntax.
    const std::string ws = host && !host->ipv6 ? " ws://" + host->ToString() : " ws:";
    return "HTTP/1.1 " + std::to_string(status) + " " +
           std::string(http::obsolete_reason(static_cast<http::status>(status))) +
           "\r\nContent-Type: " + type + "\r\n" + extra +
           "Cache-Control: no-cache\r\n"
           "Connection: close\r\n"
           "X-Content-Type-Options: nosniff\r\n"
           "X-Frame-Options: DENY\r\n"
           "Cross-Origin-Resource-Policy: same-origin\r\n"
           // Not no-referrer: that can turn the Origin of our own POSTs into "null".
           "Referrer-Policy: same-origin\r\n"
           "Content-Security-Policy: default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; "
           "img-src 'self' blob: data:; connect-src 'self'" + ws +
           "; object-src 'none'; base-uri 'none'; form-action 'self'; frame-ancestors 'none'\r\n\r\n";
}

template <typename Next>
void Server::Impl::HttpConn::Write(Next next) {
    deadline = Clock::now() + kWriteTimeout;
    const std::array<net::const_buffer, 4> parts = {
        net::buffer(head), net::buffer(body), image ? net::buffer(*image) : net::const_buffer(), net::buffer(tail)};
    // A deadline for the whole write would cut off slow but working links only
    // if they need more than 10 s for one image or 64 KB.
    net::async_write(socket, parts, [self = Self(), next](Error ec, size_t) {
        if (self->dead) return;
        if (ec) return self->Kill();
        self->head.clear();
        self->body.clear();
        self->tail.clear();
        self->image.reset();
        next(*self);
    });
}

void Server::Impl::HttpConn::Reply(int status, const std::string& type, const std::string& data,
                                   const std::string& extra) {
    phase = Phase::Closing;
    head = Head(status, type, "Content-Length: " + std::to_string(data.size()) + "\r\n" + extra);
    if (!head_only) body = data;
    Write([](HttpConn& c) { c.Finish(); });
}

// Closing at once would reset the connection if the client sent a body, and it
// might lose the reply: wait briefly for the client to close.
void Server::Impl::HttpConn::Finish() {
    phase = Phase::Closing;
    deadline = Clock::now() + 1s;
    Error ec;
    socket.shutdown(tcp::socket::shutdown_send, ec);
    WatchPeer();
}

void Server::Impl::HttpConn::WatchPeer() {
    if (watching) return;
    watching = true;
    socket.async_read_some(net::buffer(scratch), [self = Self()](Error ec, size_t) {
        self->watching = false;
        if (self->dead) return;
        if (ec) return self->Kill();
        self->WatchPeer();
    });
}

void Server::Impl::HttpConn::OnRequest(Error ec) {
    if (ec) {
        if (ec == http::error::header_limit || ec == http::error::buffer_overflow)
            return Fail(431, "request header too large");
        if (ec == http::error::end_of_stream || ec == http::error::partial_message ||
            ec.category() != make_error_code(http::error::bad_target).category())
            return Kill();
        return Fail(400, "bad request");
    }
    const auto& req = parser.get();
    const auto single = [&](http::field f, std::string* out) {
        *out = std::string(req[f]);
        return req.count(f) == 1;
    };
    head_only = req.method() == http::verb::head;

    std::string text;
    if (single(http::field::host, &text)) host = ParseAuthority(text);
    if (!host) {
        impl.Note(LogLevel::Warn, "host", "rejected a request with an unknown Host header");
        return Fail(403, "open this page by IP address, or by a bare or .local name");
    }
    if (req.count(http::field::origin) != 0 &&
        !(single(http::field::origin, &text) && OriginMatches(text, *host))) {
        impl.Note(LogLevel::Warn, "origin", "rejected a request from another web site");
        return Fail(403, "requests from other web sites are not allowed");
    }
    const auto path = DecodePath(std::string_view(req.target().data(), req.target().size()));
    if (!path) return Fail(400, "bad path");

    // Before the connection limit, so that stopping always works.
    if (*path == "/api/stop") {
        if (req.method() != http::verb::post) return Fail(405, "use POST", "Allow: POST\r\n");
        const bool ok = impl.Disarm();
        impl.Note(LogLevel::Info, "stop", "stop requested over HTTP");
        return ok ? Reply(200, "application/json", StatusJson(true, "")) : Fail(503, "motion is not available");
    }
    if (impl.BusyCount() >= kMaxBusy) {
        impl.Note(LogLevel::Warn, "busy", "too many connections, refusing new ones");
        return Fail(503, "too many connections", "Retry-After: 2\r\n");
    }
    phase = Phase::Busy;
    Route(*path);
}

void Server::Impl::HttpConn::Route(const std::string& path) {
    const auto starts = [&](const char* prefix) { return path.rfind(prefix, 0) == 0; };
    const bool video = starts("/stream/") || starts("/frame/");
    const auto method = parser.get().method();
    if (method != http::verb::get && (method != http::verb::head || video || path == "/ws"))
        return Fail(405, "method not allowed", video || path == "/ws" ? "Allow: GET\r\n" : "Allow: GET, HEAD\r\n");

    if (path == "/ws") return OnUpgrade();
    if (path == "/api/state")
        return Reply(200, "application/json", JoinState(*impl.state, impl.Holder(), 0));
    if (path == "/api/snapshots") {
        deadline = Clock::now() + 30s;
        const bool ok = impl.file_worker->Post([i = &impl, id = id] {
            i->Post<HttpConn>(id, [json = SnapshotsJson(ListSnapshots(i->deps.snapshot_dir, 200))](HttpConn& c) {
                c.Reply(200, "application/json", json);
            });
        });
        return ok ? void() : Fail(503, "busy");
    }
    if (starts("/api/")) return Fail(404, "not found");
    if (video) {
        const bool once = starts("/frame/");
        const std::string camera = path.substr(path.find('/', 1) + 1);
        if (camera != "left" && camera != "right") return Fail(404, "no such camera");
        return ServeVideo(camera, once);
    }
    if (starts("/snapshots/")) {
        const std::string name = path.substr(11);
        return IsSnapshotName(name) ? ServeFile(impl.deps.snapshot_dir, name, false) : Fail(404, "not found");
    }
    const auto name = StaticFile(path);
    return name ? ServeFile(impl.config.root, *name, true) : Fail(404, "not found");
}

void Server::Impl::HttpConn::ServeFile(const std::string& dir, const std::string& name, bool follow_links) {
    deadline = Clock::now() + 30s;  // covers a slow SD card
    const bool ok = impl.file_worker->Post([i = &impl, id = id, dir, name, follow_links] {
        auto f = std::make_shared<File>();
        uint64_t size = 0;
        f->fd = OpenBeneath(dir, name, follow_links, &size);
        f->left = size;
        std::string chunk = f->fd >= 0 ? ReadChunk(*f) : "";
        i->Post<HttpConn>(id, [f, size, name, chunk = std::move(chunk)](HttpConn& c) mutable {
            c.OnFile(f, size, name, std::move(chunk));
        });
    });
    if (!ok) Fail(503, "busy");
}

void Server::Impl::HttpConn::OnFile(std::shared_ptr<File> f, uint64_t size, const std::string& name,
                                    std::string chunk) {
    if (f->fd < 0) return Fail(404, "not found");
    if (size > 0 && chunk.empty()) return Fail(500, "cannot read the file");
    head = Head(200, ContentType(name), "Content-Length: " + std::to_string(size) + "\r\n");
    if (head_only) return Write([](HttpConn& c) { c.Finish(); });
    file = std::move(f);
    OnChunk(std::move(chunk));
}

void Server::Impl::HttpConn::OnChunk(std::string chunk) {
    // The length was already promised, so a read error can only end the connection.
    if (chunk.empty() && file->left > 0) return Kill();
    body = std::move(chunk);
    Write([](HttpConn& c) {
        if (c.file->left == 0) return c.Finish();
        c.deadline = Clock::now() + 30s;
        const bool ok = c.impl.file_worker->Post([i = &c.impl, id = c.id, f = c.file] {
            i->Post<HttpConn>(id, [chunk = ReadChunk(*f)](HttpConn& c) mutable {
                if (chunk.empty()) return c.Kill();
                c.OnChunk(std::move(chunk));
            });
        });
        if (!ok) c.Kill();
    });
}

void Server::Impl::HttpConn::ServeVideo(const std::string& camera, bool once) {
    if (!impl.deps.video) return Fail(503, "video is not available");
    // A page shows a camera once, so an older stream of it is a leftover the
    // browser did not close. It must not use up a place.
    const auto target = parser.get().target();
    if (const std::string page = QueryValue({target.data(), target.size()}, "viewer"); !once && !page.empty()) {
        const std::string key = page + "/" + camera;
        std::shared_ptr<Conn> old;
        for (const auto& c : impl.conns) {
            const auto* other = dynamic_cast<const HttpConn*>(c.second.get());
            if (other && other->address == address && other->video_key == key) old = c.second;
        }
        if (old) old->Kill();
        video_key = key;
    }
    size_t all = 0, same = 0;
    for (const auto& c : impl.conns) {
        const auto* other = dynamic_cast<const HttpConn*>(c.second.get());
        if (!other || !other->viewer || other->phase != Phase::Busy) continue;
        ++all;
        same += other->address == address;
    }
    if (all >= kMaxVideo || same >= kMaxVideoPerAddress) return Fail(503, "too many video viewers");
#ifdef TCP_NOTSENT_LOWAT
    // Don't let pictures queue up in the system behind a slow link: each one
    // waiting there makes everything the viewer sees older.
    const int waiting = 16 * 1024;
    ::setsockopt(socket.native_handle(), IPPROTO_TCP, TCP_NOTSENT_LOWAT, &waiting, sizeof waiting);
#endif
    if (!impl.StartVideo(id, camera, once, &viewer)) return Fail(503, "too many video viewers");
    deadline = Clock::time_point::max();
    WatchPeer();
    if (once) return viewer->Set(&Viewer::ready);
    head = Head(200, "multipart/x-mixed-replace; boundary=frame", "") + "--frame\r\n";
    Write([](HttpConn& c) {
        c.deadline = Clock::time_point::max();
        c.viewer->Set(&Viewer::ready);
    });
}

void Server::Impl::HttpConn::OnFrame(const camera::Jpeg& jpeg) {
    head = "Content-Type: image/jpeg\r\nContent-Length: " + std::to_string(jpeg.data->size()) + "\r\n" +
           (jpeg.note.empty() ? "" : "X-Frame: " + jpeg.note + "\r\n") + "\r\n";
    image = jpeg.data;
    // The next boundary right away: browsers show an image once they see it.
    tail = "\r\n--frame\r\n";
    Write([](HttpConn& c) {
        c.deadline = Clock::time_point::max();
        c.viewer->Set(&Viewer::ready);
    });
}

void Server::Impl::HttpConn::OnSingleFrame(const camera::Jpeg& jpeg) {
    if (!jpeg.data) return Fail(503, "no image from this camera");
    head = Head(200, "image/jpeg", "Content-Length: " + std::to_string(jpeg.data->size()) + "\r\n");
    image = jpeg.data;
    Write([](HttpConn& c) { c.Finish(); });
}

// ---------------------------------------------------------------------------
// WebSocket

struct Server::Impl::WsClient : Conn {
    WsClient(Impl& i, uint64_t n, tcp::socket s) : Conn(i, n), ws(std::move(s)) {
        phase = Phase::Busy;
        // Pings a quiet client; a pong keeps the connection, but not control:
        // browsers answer pings even when the page itself hangs.
        ws.set_option(websocket::stream_base::timeout{kRequestTimeout, kIdleTimeout, true});
        ws.read_message_max(kMaxMessage);
        ws.text(true);
    }
    std::shared_ptr<WsClient> Self() { return std::static_pointer_cast<WsClient>(shared_from_this()); }

    void Start(http::request<http::empty_body> req) {
        request = std::move(req);
        ws.async_accept(request, [self = Self()](Error ec) {
            if (self->dead) return;
            if (ec) return self->Kill();
            self->open = true;
            self->last_message = Clock::now();
            self->results.push_back(HelloJson(self->id, self->impl.deps.service_name, self->impl.deps.version));
            self->state = self->impl.state;
            self->impl.Note(LogLevel::Info, "connect", "browser " + std::to_string(self->id) + " connected");
            self->Pump();
            self->Read();
        });
    }

    void Read() {
        ws.async_read(buffer, [self = Self()](Error ec, size_t) {
            if (self->dead) return;
            if (ec) return self->Kill();
            if (self->ws.got_text()) {
                const auto data = self->buffer.cdata();
                try {
                    self->OnMessage(std::string_view(static_cast<const char*>(data.data()), data.size()));
                } catch (...) {
                    return self->Kill();  // rather than leave a client nobody listens to
                }
            }
            self->buffer.consume(self->buffer.size());
            if (!self->dead) self->Read();
        });
    }

    void OnKill() override {
        LoseControl("disconnected");
        if (open) impl.Note(LogLevel::Info, "disconnect", "browser " + std::to_string(id) + " disconnected");
        Error ec;
        beast::get_lowest_layer(ws).close(ec);
    }
    void LoseControl(const char* why) {
        if (!impl.deps.source) return;
        if (impl.Holder() == id)
            impl.Note(LogLevel::Warn, "lost", "browser " + std::to_string(id) + " " + why + ", control released");
        impl.deps.source->ClientGone(id);
    }
    void Check(Clock::time_point now) override {
        if (WentSilent(now)) return Kill();
        Conn::Check(now);
    }

    // Closed, and not just out of control: what is still on its way must not be
    // obeyed when it arrives. Clients that only listen or use the cameras may stay.
    bool WentSilent(Clock::time_point now) const { return open && steers && now - last_message > kSilentTimeout; }

    void OnMessage(std::string_view text);
    void Control(const ClientMessage& m);
    void Slow(const ClientMessage& m);
    void Result(const std::string& message_id, bool ok, const std::string& error) {
        if (message_id.empty()) return;
        if (results.size() >= kMaxQueuedResults) return Kill();
        results.push_back(ResultJson(message_id, ok, error));
        Pump();
    }
    void Pump();

    websocket::stream<tcp::socket> ws;
    http::request<http::empty_body> request;
    beast::flat_buffer buffer;
    bool open = false;
    Clock::time_point last_message{};
    bool steers = false;    // has pinged, or sent something about the motion
    Lateness lateness;

    double tokens = kMessageBurst;
    Clock::time_point tokens_at = Clock::now();
    int jobs = 0;

    // Outgoing. Only results are queued; state is replaced by the newest one
    // and logs are read from the shared buffer, so a slow client costs nothing.
    std::string writing;  // non-empty while a write is running
    std::deque<std::string> results;
    std::shared_ptr<const StateParts> state;
    uint64_t log_seq = 0;
};

void Server::Impl::WsClient::Pump() {
    if (dead || !open || !writing.empty()) return;
    if (!results.empty()) {
        writing = std::move(results.front());
        results.pop_front();
    } else if (state) {
        writing = JoinState(*state, impl.Holder(), id);
        state.reset();
    } else if (!impl.logs.empty() && impl.logs.back().seq > log_seq) {
        writing = "{\"type\":\"log\",\"entries\":[";
        bool first = true;
        for (const LogItem& l : impl.logs) {
            if (l.seq <= log_seq) continue;
            if (!first) writing += ',';
            first = false;
            writing += l.json;
        }
        writing += "]}";
        log_seq = impl.logs.back().seq;
    } else {
        return;
    }
    deadline = Clock::now() + kWriteTimeout;
    ws.async_write(net::buffer(writing), [self = Self()](Error ec, size_t) {
        if (self->dead) return;
        if (ec) return self->Kill();
        self->deadline = Clock::time_point::max();
        self->writing.clear();
        self->Pump();
    });
}

void Server::Impl::WsClient::OnMessage(std::string_view text) {
    ClientMessage m;
    std::string error;
    const bool ok = ParseMessage(text, &m, &error);
    using Type = ClientMessage::Type;
    if (m.type == Type::Disarm) impl.Disarm();

    const auto now = Clock::now();
    if (m.type != Type::Unknown) {
        if (WentSilent(now)) return Kill();
        last_message = now;
        if (m.type < Type::Stream) steers = true;
        if (impl.deps.source) impl.deps.source->KeepAlive(id);
    }
    if (m.type == Type::Disarm) return Result(m.id, impl.deps.motion != nullptr, "motion is not available");

    tokens = std::min(kMessageBurst, tokens + kMessagesPerSecond * std::chrono::duration<double>(now - tokens_at).count());
    tokens_at = now;
    if (tokens < 1) {
        impl.Note(LogLevel::Warn, "flood", "browser " + std::to_string(id) + " sends too many messages");
        return Result(m.id, false, "too many messages");
    }
    tokens -= 1;
    if (!ok) {
        impl.Note(LogLevel::Warn, "invalid", "bad message from browser " + std::to_string(id) + ": " + error);
        return Result(m.id, false, error);
    }
    if (m.sent_ms && lateness.Of(*m.sent_ms, now) > kMaxLateMs && m.MustBeOnTime()) {
        impl.Note(LogLevel::Warn, "late", "ignored commands from browser " + std::to_string(id) + " that arrived late");
        return Result(m.id, false, "arrived too late, try again");
    }
    if (m.type >= Type::Stream) return Slow(m);
    Control(m);
}

// Everything here is quick and handled in order, on the spot.
void Server::Impl::WsClient::Control(const ClientMessage& m) {
    using Type = ClientMessage::Type;
    WebSource* source = impl.deps.source;
    if (m.type == Type::Ping) return Result(m.id, true, "");
    if (!source) return Result(m.id, false, "motion is not available");
    const char* no_control = "take control first";

    switch (m.type) {
        case Type::Acquire: {
            const uint64_t before = impl.Holder();
            const bool ok = source->Acquire(id, m.flag);
            if (ok && before != id)
                impl.Note(LogLevel::Info, "acquire", "browser " + std::to_string(id) + " took control" +
                          (before ? " from browser " + std::to_string(before) : ""));
            return Result(m.id, ok, "another browser has control");
        }
        case Type::Release: source->Release(id); return Result(m.id, true, "");
        case Type::Jog: return Result(m.id, source->Jog(id, m.yaw, m.pitch, m.flag), no_control);
        case Type::Aim: return Result(m.id, source->Aim(id, m.yaw, m.pitch), no_control);
        case Type::Trigger: return Result(m.id, source->Trigger(id, m.value), no_control);
        case Type::TrackStop:
            if (impl.deps.tracker) impl.deps.tracker->Drop();
            return Result(m.id, true, "");
        default: break;
    }
    if (source->holder() != id) return Result(m.id, false, no_control);
    std::string error;
    if (m.type == Type::Track) {
        if (!impl.deps.tracker) return Result(m.id, false, "tracking is not available");
        std::optional<Clock::time_point> taken;
        if (m.taken_ms) {
            const Clock::time_point t{std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double, std::milli>(*m.taken_ms))};
            if (t <= Clock::now() && Clock::now() - t < 2s) taken = t;
        }
        const bool ok = impl.deps.tracker->Lock(m.name, m.x, m.y, taken, m.flag, SourceId::Web, &error);
        return Result(m.id, ok, error);
    }
    if (m.type == Type::Crosshair || m.type == Type::Calibrate) {
        CalibrationControl* c = impl.deps.calibration;
        if (!c) return Result(m.id, false, "calibration is not available");
        const bool ok = m.type == Type::Crosshair ? c->SetCrosshair(m.name, m.x, m.y, &error)
                        : m.action == "start"     ? c->StartMotion(m.name, &error)
                        : m.action == "finish"    ? c->FinishMotion(&error)
                                                  : (c->CancelMotion(), true);
        return Result(m.id, ok, error);
    }
    if (!impl.deps.motion) return Result(m.id, false, "motion is not available");
    MotionCommand c;
    c.source = SourceId::Web;
    switch (m.type) {
        case Type::Arm: c.type = MotionCommand::Type::Arm; break;
        case Type::Home: c.type = MotionCommand::Type::Home; break;
        case Type::Goto:
        case Type::ConfirmPosition:
            c.type = m.type == Type::Goto ? MotionCommand::Type::Goto : MotionCommand::Type::ConfirmPosition;
            c.yaw_rev = m.yaw;
            c.pitch_rev = m.pitch;
            break;
        default: return Result(m.id, false, "unknown message type");
    }
    impl.deps.motion->Push(c);
    Result(m.id, true, "");
}

// Cameras and network: in order among themselves, on their own threads.
void Server::Impl::WsClient::Slow(const ClientMessage& m) {
    using Type = ClientMessage::Type;
    const bool hotspot = m.type == Type::Hotspot;
    if (hotspot ? !impl.deps.network : !impl.deps.cameras)
        return Result(m.id, false, hotspot ? "network control is not available" : "cameras are not available");

    const auto run = [i = &impl, m](std::string* error) {
        camera::CameraService* cameras = i->deps.cameras;
        switch (m.type) {
            case Type::Stream: cameras->SetStreaming(m.flag); return true;
            case Type::Camera:
                // What was followed will be somewhere else.
                if (m.settings.upside_down && i->deps.tracker) i->deps.tracker->Drop();
                return cameras->ApplySettings(m.name, m.settings, error);
            case Type::Preset: return cameras->ApplyPreset(m.name, error);
            case Type::PresetSave: return cameras->SavePreset(m.name, error);
            case Type::PresetDelete: return cameras->DeletePreset(m.name, error);
            case Type::Snapshot: return cameras->RequestSnapshot(error);
            case Type::Hotspot: return m.flag ? i->deps.network->StartHotspot(error) : i->deps.network->UseWifi(error);
            default: return false;
        }
    };
    Worker& worker = hotspot ? *impl.network_worker : *impl.camera_worker;
    const bool queued = jobs < kMaxClientJobs && worker.Post([i = &impl, id = id, message_id = m.id, run] {
        std::string error;
        bool ok = false;
        try {
            ok = run(&error);
        } catch (const std::exception& e) {
            error = e.what();
        }
        if (!ok && error.empty()) error = "refused";
        i->Post<WsClient>(id, [message_id, ok, error](WsClient& c) {
            --c.jobs;
            c.Result(message_id, ok, error);
        });
    });
    if (!queued) return Result(m.id, false, "busy, try again");
    ++jobs;
}

void Server::Impl::HttpConn::OnUpgrade() {
    if (!websocket::is_upgrade(parser.get()))
        return Fail(426, "this is a WebSocket", "Upgrade: websocket\r\n");
    // From here on it is a WebSocket client with an id of its own.
    const auto client = std::make_shared<WsClient>(impl, impl.next_id++, std::move(socket));
    impl.conns[client->id] = client;
    client->Start(parser.release());
    Kill();
}

// ---------------------------------------------------------------------------
// Server

size_t Server::Impl::BusyCount() const {
    size_t n = 0;
    for (const auto& c : conns) n += c.second->phase == Conn::Phase::Busy;
    return n;
}

void Server::Impl::Accept() {
    acceptor.async_accept([this](Error ec, tcp::socket s) {
        if (ec == net::error::operation_aborted || !acceptor.is_open()) return;
        if (ec) {  // out of file descriptors, most likely: do not spin
            Note(LogLevel::Error, "accept", "cannot accept connections: " + ec.message());
            accept_paused = true;
            return;
        }
        Accept();  // first, so that an exception below cannot end the loop
        if (conns.size() >= kMaxConnections) {
            for (const auto& c : conns) {
                if (c.second->phase == Conn::Phase::Busy) continue;
                const auto oldest = c.second;
                oldest->Kill();
                break;
            }
        }
        SetUpSocket(s);
        const auto c = std::make_shared<HttpConn>(*this, next_id++, std::move(s));
        conns[c->id] = c;
        c->Start();
    });
}

void Server::Impl::Housekeeping() {
    timer.expires_after(100ms);
    timer.async_wait([this](Error ec) {
        if (ec) return;
        Housekeeping();
        const auto now = Clock::now();
        const auto all = conns;  // Check() may remove entries
        for (const auto& c : all) c.second->Check(now);
        ReapVideo();
        if (accept_paused) {
            accept_paused = false;
            Accept();
        }
    });
}

void Server::Impl::OnTick(std::shared_ptr<const StateParts> parts) {
    state = std::move(parts);
    for (const auto& c : conns)
        if (auto* ws = dynamic_cast<WsClient*>(c.second.get())) ws->state = state;
    PumpAll();
}

void Server::Impl::OnLogs(std::vector<LogItem> added) {
    for (auto& l : added) logs.push_back(std::move(l));
    while (logs.size() > kMaxLogs) logs.pop_front();
    PumpAll();
}

void Server::Impl::PumpAll() {
    const auto all = conns;
    for (const auto& c : all)
        if (auto* ws = dynamic_cast<WsClient*>(c.second.get())) ws->Pump();
}

void Server::Impl::CollectLogs() {
    std::vector<std::pair<LogLevel, std::string>> lines;
    { std::lock_guard<std::mutex> l(notes_mutex); lines.swap(notes); }
    for (const auto& line : lines) Log(line.first, "web", line.second);
    std::vector<LogItem> added;
    for (const LogEntry& e : RecentLogs(last_log, kMaxLogs)) {
        added.push_back({e.seq, LogEntryJson(e)});
        last_log = e.seq;
    }
    if (added.empty()) return;
    net::post(io, [this, added = std::move(added)]() mutable { OnLogs(std::move(added)); });
}

void Server::Impl::Tick() {
    NetworkStatus n;
    { std::lock_guard<std::mutex> l(network_mutex); n = network; }
    auto parts = std::make_shared<const StateParts>(StateJson(deps.state ? deps.state->Get() : SystemState{}, n));
    net::post(io, [this, parts] { OnTick(parts); });
}

void Server::Impl::PollNetwork() {
    NetworkStatus n = deps.network->Get();
    std::lock_guard<std::mutex> l(network_mutex);
    network = std::move(n);
}

void Server::Impl::Note(LogLevel level, const char* kind, const std::string& text) {
    NoteLimit& limit = note_limits[kind];
    const auto now = Clock::now();
    if (now - limit.since > 10s) limit = {now, 0};
    if (++limit.count > 10) return;
    std::lock_guard<std::mutex> l(notes_mutex);
    notes.emplace_back(level, text + (limit.count == 10 ? " (more of these are not logged for a while)" : ""));
}

bool Server::Impl::StartVideo(uint64_t conn, const std::string& camera, bool once, std::shared_ptr<Viewer>* viewer) {
    ReapVideo();
    if (videos.size() >= kMaxVideoThreads) return false;
    VideoThread& v = videos.emplace_back();
    try {
        v.thread = std::thread(&Impl::VideoLoop, this, &v, conn, camera, once);
    } catch (const std::system_error&) {
        videos.pop_back();
        return false;
    }
    *viewer = v.viewer;
    return true;
}

void Server::Impl::ReapVideo() {
    for (auto it = videos.begin(); it != videos.end();) {
        if (!it->done) { ++it; continue; }
        it->thread.join();
        it = videos.erase(it);
    }
}

void Server::Impl::VideoLoop(VideoThread* self, uint64_t conn, std::string camera, bool once) {
    struct Watching {
        camera::VideoFeed& feed;
        const std::string& camera;
        Watching(camera::VideoFeed& f, const std::string& c) : feed(f), camera(c) { feed.AddViewer(camera); }
        ~Watching() { feed.RemoveViewer(camera); }
    };
    try {
        const Watching watching(*deps.video, camera);
        Viewer& v = *self->viewer;
        const auto give_up = Clock::now() + kFrameTimeout;
        uint64_t seq = 0;
        while (true) {
            {
                std::unique_lock<std::mutex> l(v.m);
                v.cv.wait(l, [&] { return v.ready || v.cancelled; });
                if (v.cancelled) break;
            }
            const auto asked = Clock::now();
            camera::Jpeg jpeg;
            const int wait_ms = static_cast<int>(std::chrono::milliseconds(kVideoSlice).count());
            if (deps.video->WaitNext(camera, seq, wait_ms, &jpeg) && jpeg.data && !jpeg.data->empty()) {
                seq = jpeg.seq;
                if (once) {
                    Post<HttpConn>(conn, [jpeg](HttpConn& c) { c.OnSingleFrame(jpeg); });
                    break;
                }
                { std::lock_guard<std::mutex> l(v.m); v.ready = false; }
                Post<HttpConn>(conn, [jpeg](HttpConn& c) { c.OnFrame(jpeg); });
                continue;
            }
            if (once && Clock::now() >= give_up) {
                Post<HttpConn>(conn, [](HttpConn& c) { c.OnSingleFrame({}); });
                break;
            }
            // An absent camera may return at once instead of waiting.
            if (Clock::now() - asked < 20ms) {
                std::unique_lock<std::mutex> l(v.m);
                v.cv.wait_for(l, 50ms, [&] { return v.cancelled; });
            }
        }
    } catch (...) {
        Post<HttpConn>(conn, [](HttpConn& c) { c.Kill(); });
    }
    self->done = true;
}

bool Server::Impl::Start(std::string* error) {
    std::lock_guard<std::mutex> l(lifecycle);
    const auto fail = [&](const std::string& text) {
        if (error) *error = text;
        Error ignored;
        acceptor.close(ignored);
        return false;
    };
    if (started || stopped) {  // keep the running acceptor
        if (error) *error = "the web server was already started";
        return false;
    }
    Error ec;
    const auto address = net::ip::make_address(config.bind, ec);
    if (ec) return fail("web.bind '" + config.bind + "' is not an IP address");
    const tcp::endpoint endpoint(address, static_cast<uint16_t>(config.port));
    const std::string where = "port " + std::to_string(config.port) + " on " + config.bind;
    acceptor.open(endpoint.protocol(), ec);
    if (ec) return fail("cannot open a socket: " + ec.message());
    ::fcntl(acceptor.native_handle(), F_SETFD, FD_CLOEXEC);
    acceptor.set_option(net::socket_base::reuse_address(true), ec);
    if (address.is_v6()) acceptor.set_option(net::ip::v6_only(false), ec);
    acceptor.bind(endpoint, ec);
    if (!ec) acceptor.listen(128, ec);
    if (ec) return fail("cannot listen on " + where + ": " + ec.message());
    port = acceptor.local_endpoint(ec).port();

    state = std::make_shared<const StateParts>(StateJson(deps.state ? deps.state->Get() : SystemState{}, {}));
    Accept();
    Housekeeping();
    file_worker = std::make_unique<Worker>(2, 128);
    camera_worker = std::make_unique<Worker>(1, 64);
    network_worker = deps.network ? std::make_unique<Worker>(1, 16, 1000ms, [this] { PollNetwork(); }) : nullptr;
    log_worker = std::make_unique<Worker>(1, 1, 100ms, [this] { CollectLogs(); });
    tick_worker = std::make_unique<Worker>(1, 1, kStateEvery, [this] { Tick(); });
    io_thread = std::thread([this] {
        // An exception (out of memory, say) must not end the thread that
        // handles STOP.
        while (true) {
            try {
                io.run();
                return;
            } catch (const std::exception& e) {
                Note(LogLevel::Error, "internal", std::string("internal error: ") + e.what());
            }
        }
    });
    started = true;
    LOG_INFO("web") << "listening on " << config.bind << " port " << port.load();
    return true;
}

void Server::Impl::Stop() {
    std::lock_guard<std::mutex> l(lifecycle);
    if (!started || stopped) return;
    stopped = true;
    for (Worker* w : {tick_worker.get(), log_worker.get(), camera_worker.get(), network_worker.get(), file_worker.get()})
        if (w) w->RequestStop();
    net::post(io, [this] {
        Error ec;
        acceptor.close(ec);
        timer.cancel();
        const auto all = conns;
        for (const auto& c : all) c.second->Kill();  // also gives control up and cancels viewers
        io.stop();
    });
    io_thread.join();
    for (VideoThread& v : videos) v.thread.join();
    videos.clear();
    tick_worker.reset();
    log_worker.reset();
    camera_worker.reset();
    network_worker.reset();
    file_worker.reset();
    for (const auto& line : notes) Log(line.first, "web", line.second);
    LOG_INFO("web") << "stopped";
}

Server::Server(const WebConfig& config, ServerDeps deps) : impl_(std::make_unique<Impl>(config, std::move(deps))) {}
Server::~Server() { impl_->Stop(); }
bool Server::Start(std::string* error) { return impl_->Start(error); }
void Server::Stop() { impl_->Stop(); }
int Server::port() const { return impl_->port; }

}  // namespace turret::web
