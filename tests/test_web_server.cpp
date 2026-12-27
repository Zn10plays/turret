#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <boost/asio.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/websocket.hpp>
#include <boost/json.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <condition_variable>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <thread>

#include "../src/web/http_util.h"
#include "../src/web/lateness.h"
#include "../src/web/messages.h"
#include "turret/web/server.h"

using namespace turret;
using namespace std::chrono_literals;
namespace fs = std::filesystem;
namespace net = boost::asio;
namespace beast = boost::beast;
namespace json = boost::json;
using Clock = std::chrono::steady_clock;

namespace {

// Lets a test hold up a "slow" dependency.
struct Gate {
    std::mutex m;
    std::condition_variable cv;
    bool closed = false;
    void Close() { std::lock_guard<std::mutex> l(m); closed = true; }
    void Open() { { std::lock_guard<std::mutex> l(m); closed = false; } cv.notify_all(); }
    void Pass() { std::unique_lock<std::mutex> l(m); cv.wait(l, [&] { return !closed; }); }
};

struct FakeCameras : camera::CameraService {
    Gate gate;
    std::mutex m;
    std::vector<std::string> calls;
    camera::CameraSettings last;
    void Add(const std::string& s) { gate.Pass(); std::lock_guard<std::mutex> l(m); calls.push_back(s); }
    std::vector<std::string> Calls() { std::lock_guard<std::mutex> l(m); return calls; }
    void SetStreaming(bool on) override { Add(on ? "on" : "off"); }
    bool ApplySettings(const std::string& c, const camera::CameraSettings& s, std::string*) override {
        { std::lock_guard<std::mutex> l(m); last = s; }
        Add("settings:" + c);
        return true;
    }
    bool ApplyPreset(const std::string& n, std::string* e) override {
        Add("preset:" + n);
        if (n == "nope") { *e = "no such preset"; return false; }
        if (n == "throw") throw std::runtime_error("boom");
        return true;
    }
    bool SavePreset(const std::string& n, std::string*) override { Add("save:" + n); return true; }
    bool DeletePreset(const std::string& n, std::string*) override { Add("delete:" + n); return true; }
    bool RequestSnapshot(std::string*) override { Add("snapshot"); return true; }
    void NudgeRoi(int, int) override {}
};

struct FakeVideo : camera::VideoFeed {
    std::atomic<int> viewers{0}, added{0};
    std::atomic<bool> images{true};
    void AddViewer(const std::string&) override { ++viewers; ++added; }
    void RemoveViewer(const std::string&) override { --viewers; }
    bool WaitNext(const std::string& camera, uint64_t after, int timeout_ms, camera::Jpeg* out) override {
        if (!images || camera != "left") {
            std::this_thread::sleep_for(std::chrono::milliseconds(timeout_ms));
            return false;
        }
        std::this_thread::sleep_for(10ms);
        out->seq = after + 1;
        out->note = after == 0 ? "" : R"({"t":1})";
        out->data = std::make_shared<std::vector<unsigned char>>(50000, static_cast<unsigned char>('A' + after % 26));
        return true;
    }
};

struct FakeNetwork : NetworkControl {
    Gate gate;
    std::atomic<int> hotspot{-1};
    NetworkStatus Get() override {
        gate.Pass();
        NetworkStatus n;
        n.available = true;
        n.mode = "wifi";
        n.ssid = "caf\xe9";  // Latin-1, not UTF-8
        n.signal = 60;
        n.addresses = {{"eth0", "192.168.50.2"}};
        return n;
    }
    bool StartHotspot(std::string*) override { gate.Pass(); hotspot = 1; return true; }
    bool UseWifi(std::string* e) override { hotspot = 0; *e = "no known network"; return false; }
};

struct TempDir {
    fs::path path;
    TempDir() {
        char t[] = "/tmp/turret_web_XXXXXX";
        path = ::mkdtemp(t);
    }
    ~TempDir() { fs::remove_all(path); }
    void Write(const std::string& name, const std::string& data) const {
        fs::create_directories((path / name).parent_path());
        std::ofstream(path / name, std::ios::binary) << data;
    }
};

struct Rig {
    StateStore state;
    MotionCommandQueue motion;
    WebSource source{TeleopConfig{}};
    FakeCameras cameras;
    FakeVideo video;
    FakeNetwork network;
    TempDir dir;
    std::unique_ptr<web::Server> server;

    explicit Rig(bool optional = true) {
        dir.Write("web/index.html", "<!DOCTYPE html>hello");
        dir.Write("web/js/app.js", "let a=1;");
        dir.Write("web/.hidden", "secret");
        dir.Write("secret.txt", "secret");
        dir.Write("snaps/a.png", "PNG-A");
        dir.Write("snaps/b.png", "PNG-BB");
        dir.Write("snaps/notes.txt", "secret");
        web::ServerDeps d;
        d.state = &state;
        d.motion = &motion;
        d.source = &source;
        if (optional) { d.cameras = &cameras; d.video = &video; d.network = &network; }
        d.service_name = "turret (test)";
        d.version = "1.2.3";
        d.snapshot_dir = (dir.path / "snaps").string();
        WebConfig c;
        c.bind = "127.0.0.1";
        c.port = 0;
        c.root = (dir.path / "web").string();
        server = std::make_unique<web::Server>(c, d);
        std::string error;
        REQUIRE(server->Start(&error));
        REQUIRE(server->port() > 0);
    }
    ~Rig() { cameras.gate.Open(); network.gate.Open(); server->Stop(); }
    int port() const { return server->port(); }
    std::string Host() const { return "127.0.0.1:" + std::to_string(port()); }
};

template <typename F>
bool Eventually(F f, std::chrono::milliseconds limit = 2000ms) {
    const auto end = Clock::now() + limit;
    while (!f()) {
        if (Clock::now() > end) return false;
        std::this_thread::sleep_for(5ms);
    }
    return true;
}

class Raw {
public:
    // Any 127.x.x.x works as a source address, to look like different computers.
    explicit Raw(int port, int timeout_s = 5, const char* from = "127.0.0.1") {
        fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_port = htons(static_cast<uint16_t>(port));
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        sockaddr_in source{};
        source.sin_family = AF_INET;
        ::inet_pton(AF_INET, from, &source.sin_addr);
        ::bind(fd_, reinterpret_cast<sockaddr*>(&source), sizeof(source));
        const timeval tv{timeout_s, 0};
        ::setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        connected_ = ::connect(fd_, reinterpret_cast<sockaddr*>(&a), sizeof(a)) == 0;
    }
    ~Raw() { Close(); }
    Raw& operator=(Raw&& o) noexcept { Close(); fd_ = o.fd_; connected_ = o.connected_; o.fd_ = -1; return *this; }
    Raw(Raw&& o) noexcept : fd_(o.fd_), connected_(o.connected_) { o.fd_ = -1; }
    void Close() { if (fd_ >= 0) ::close(fd_); fd_ = -1; }
    bool connected() const { return connected_; }
    void Send(const std::string& s) { (void)!::send(fd_, s.data(), s.size(), MSG_NOSIGNAL); }
    // One recv: "" on close or timeout.
    std::string Recv() {
        char b[65536];
        const ssize_t n = ::recv(fd_, b, sizeof(b), 0);
        return n > 0 ? std::string(b, static_cast<size_t>(n)) : "";
    }
    std::string All() {
        std::string out;
        for (std::string s = Recv(); !s.empty(); s = Recv()) out += s;
        return out;
    }

private:
    int fd_ = -1;
    bool connected_ = false;
};

struct Response {
    int status = 0;
    std::string head, body;
    bool Has(const std::string& s) const { return head.find(s) != std::string::npos; }
};

Response Request(const Rig& rig, const std::string& method, const std::string& target,
                 const std::string& extra = "", const char* host = nullptr) {
    Raw c(rig.port());
    c.Send(method + " " + target + " HTTP/1.1\r\nHost: " + (host ? host : rig.Host()) + "\r\n" + extra + "\r\n");
    const std::string all = c.All();
    Response r;
    const size_t split = all.find("\r\n\r\n");
    if (split == std::string::npos) return r;
    r.head = all.substr(0, split);
    r.body = all.substr(split + 4);
    r.status = std::stoi(r.head.substr(9, 3));
    return r;
}
Response Get(const Rig& rig, const std::string& target) { return Request(rig, "GET", target); }

class Ws {
public:
    explicit Ws(int port, const std::string& origin = "", bool expect = true) : ws_(io_) {
        ws_.next_layer().connect({net::ip::make_address("127.0.0.1"), static_cast<uint16_t>(port)});
        const std::string host = "127.0.0.1:" + std::to_string(port);
        ws_.set_option(beast::websocket::stream_base::decorator([&](beast::websocket::request_type& r) {
            if (!origin.empty()) r.set(beast::http::field::origin, origin);
        }));
        boost::system::error_code ec;
        ws_.handshake(host, "/ws", ec);
        ok = !ec;
        if (!expect) return;
        REQUIRE(ok);
        const json::object hello = Next();
        REQUIRE(hello.at("type") == "hello");
        id = hello.at("client").to_number<uint64_t>();
    }
    void Send(const std::string& s) { boost::system::error_code ec; ws_.write(net::buffer(s), ec); }
    // Next message; empty on timeout or when closed.
    json::object Next(std::chrono::milliseconds limit = 3000ms) {
        if (!reading_) {
            reading_ = true;
            ws_.async_read(buffer_, [this](boost::system::error_code ec, size_t) { reading_ = false; closed = bool(ec); });
        }
        const auto end = Clock::now() + limit;
        while (reading_ && Clock::now() < end) { io_.restart(); io_.run_one_until(end); }
        if (reading_ || closed) return {};
        const std::string text = beast::buffers_to_string(buffer_.data());
        buffer_.consume(buffer_.size());
        return json::parse(text).as_object();
    }
    json::object NextOf(const std::string& type, std::chrono::milliseconds limit = 3000ms) {
        const auto end = Clock::now() + limit;
        while (Clock::now() < end && !closed) {
            json::object o = Next(std::chrono::duration_cast<std::chrono::milliseconds>(end - Clock::now()) + 1ms);
            if (!o.empty() && o.at("type").as_string() == type) return o;
        }
        return {};
    }
    // Send with an id and return the error ("" = ok).
    std::string Do(const std::string& fields) {
        const int n = ++sent_;
        Send("{\"id\":" + std::to_string(n) + "," + fields + "}");
        while (true) {
            const json::object r = NextOf("result");
            if (r.empty()) return "no result";
            if (r.at("id") != n) continue;
            if (r.at("ok").as_bool()) return "";
            return "error: " + std::string(r.at("error").as_string());
        }
    }
    bool Yours(uint64_t* holder = nullptr) {
        const json::object s = NextOf("state");
        REQUIRE_FALSE(s.empty());
        if (holder) *holder = s.at("control").at("holder").to_number<uint64_t>();
        return s.at("control").at("yours").as_bool();
    }
    // Vanish without a close frame.
    void Drop() { boost::system::error_code ec; ws_.next_layer().close(ec); }

    uint64_t id = 0;
    bool ok = false, closed = false;

private:
    net::io_context io_;
    beast::websocket::stream<net::ip::tcp::socket> ws_;
    beast::flat_buffer buffer_;
    bool reading_ = false;
    int sent_ = 0;
};

using Cmd = MotionCommand::Type;
bool Stopped(MotionCommandQueue& q) {
    for (const auto& c : q.Drain()) if (c.type == Cmd::Disarm) return true;
    return false;
}

}  // namespace

// --- helpers ---------------------------------------------------------------

TEST_CASE("host header") {
    for (const char* ok : {"192.168.50.2:8080", "10.42.0.1", "localhost:8081", "LOCALHOST", "pi", "pi.local:8080",
                           "a.b.local", "[::1]:8080", "[FE80::1]", "my_pi-2"})
        CHECK(web::ParseAuthority(ok));
    for (const char* bad : {"", "evil.com", "evil.com:8080", "pi.local.evil.com", "192.168.50.2.evil.com", "local.",
                            ".local", "pi..local", "pi:", "pi:0", "pi:65536", "pi:8a", "pi:80:80", "::1", "[::1", "[::1]x",
                            "[evil.com]", "user@pi", "pi/x", "1.2.3", "256.1.1.1", "pi local", "[fe80::1%eth0]"})
        CHECK_FALSE(web::ParseAuthority(bad));
    CHECK(*web::ParseAuthority("[0:0::1]:80") == *web::ParseAuthority("[::1]"));
}

TEST_CASE("origin against host") {
    const auto match = [](const char* o, const char* h) { return web::OriginMatches(o, *web::ParseAuthority(h)); };
    CHECK(match("http://pi.local:8080", "pi.local:8080"));
    CHECK(match("HTTP://PI.local:8080", "pi.LOCAL:8080"));
    CHECK(match("http://pi", "pi:80"));
    CHECK(match("http://[::1]:8080", "[0::1]:8080"));
    CHECK_FALSE(match("null", "pi"));
    CHECK_FALSE(match("", "pi"));
    CHECK_FALSE(match("http://", "pi"));
    CHECK_FALSE(match("http://pi.local:8081", "pi.local:8080"));
    CHECK_FALSE(match("http://pi.local", "pi.local:8080"));
    CHECK_FALSE(match("https://pi.local:8080", "pi.local:8080"));
    CHECK_FALSE(match("http://evil.com", "pi"));
    CHECK_FALSE(match("http://pi.local:8080/", "pi.local:8080"));
    CHECK_FALSE(match("http://pi.local:8080@evil.com", "pi.local:8080"));
    CHECK_FALSE(match("file://pi", "pi"));
}

TEST_CASE("invalid UTF-8 is replaced") {
    CHECK(web::ValidUtf8("gr\xc3\xbc\xc3\x9f \xe2\x82\xac \xf0\x9f\x8c\x99") == "gr\xc3\xbc\xc3\x9f \xe2\x82\xac \xf0\x9f\x8c\x99");
    CHECK(web::ValidUtf8("a\xff" "b") == "a\xEF\xBF\xBD" "b");
    CHECK(web::ValidUtf8("\xe2\x82") == "\xEF\xBF\xBD\xEF\xBF\xBD");
    for (const char* bad : {"\xc0\x80", "\xed\xa0\x80", "\xf4\x90\x80\x80", "\xe0\x80\x80"})
        CHECK(web::ValidUtf8(bad).find("\xEF\xBF\xBD") == 0);
}

TEST_CASE("numbers that are not finite are still JSON") {
    SystemState s;
    s.motion.yaw.position = std::nan("");
    s.motion.pitch.torque = -std::numeric_limits<double>::infinity();
    s.vision.cameras.resize(2);
    s.vision.cameras[0].fps = std::numeric_limits<double>::infinity();
    const auto o = json::parse(web::JoinState(web::StateJson(s, {}), 0, 0));
    CHECK(o.at("motion").at("yaw").at("position").to_number<double>() == 0);
    CHECK(o.at("motion").at("pitch").at("torque").to_number<double>() == 0);
    CHECK(o.at("vision").at("cameras").at(0).at("fps").to_number<double>() == 0);
}

TEST_CASE("message validation") {
    web::ClientMessage m;
    std::string e;
    const auto parse = [&](const std::string& s) { m = {}; e.clear(); return web::ParseMessage(s, &m, &e); };
    using T = web::ClientMessage::Type;
    CHECK(parse(R"({"type":"jog","yaw":1,"pitch":-0.5,"fine":true})"));
    CHECK((m.yaw == 1 && m.pitch == -0.5 && m.flag));
    for (const char* bad : {"", "x", "[]", "1", "null", "{", "{}", R"({"type":5})", R"({"type":"fly"})",
             R"({"type":"jog","yaw":"1","pitch":0})", R"({"type":"jog","yaw":1})", R"({"type":"jog","yaw":null,"pitch":0})",
             R"({"type":"jog","yaw":NaN,"pitch":0})", R"({"type":"jog","yaw":1e999,"pitch":0})",
             R"({"type":"jog","yaw":Infinity,"pitch":0})", R"({"type":"jog","yaw":0,"pitch":0,"fine":1})",
             R"({"type":"goto","yaw":0.1})", R"({"type":"acquire","force":"yes"})", R"({"type":"stream"})",
             R"({"type":"hotspot","on":1})", R"({"type":"arm","id":"x"})", R"({"type":"preset","name":""})",
             R"({"type":"preset","name":"a\nb"})", R"({"type":"camera","settings":{"width":1}})",
             R"({"type":"camera","camera":"up","settings":{"width":1}})", R"({"type":"camera","camera":"","settings":{}})",
             R"({"type":"camera","camera":"","settings":{"width":1.5}})", R"({"type":"camera","camera":"","settings":{"width":1e300}})",
             R"({"type":"camera","camera":"","settings":{"width":-1}})", R"({"type":"camera","camera":"","settings":{"bogus":1}})",
             R"({"type":"camera","camera":"","settings":{"auto_exposure":1}})",
             R"({"type":"camera","camera":"","settings":{"upside_down":"yes"}})", R"({"type":"arm"} x)"})
        { INFO(bad); CHECK_FALSE(parse(bad)); CHECK_FALSE(e.empty()); }
    CHECK_FALSE(parse(std::string(5000, '[')));
    CHECK_FALSE(parse(R"({"type":"arm","x":)" + std::string(20, '[') + std::string(20, ']') + "}"));
    CHECK(parse(R"({"type":"disarm","id":"x","yaw":{}})"));
    CHECK(m.type == T::Disarm);
    CHECK(parse(R"({"type":"camera","camera":"right","settings":{"width":640,"offset_x":-1,"exposure_us":1500.5,"auto_exposure":false,"upside_down":true}})"));
    CHECK((m.settings.width == 640 && m.settings.offset_x == -1 && m.settings.exposure_us == 1500.5));
    CHECK((m.settings.auto_exposure == false && !m.settings.height && m.settings.upside_down == true));
}

// --- HTTP ------------------------------------------------------------------

TEST_CASE("static files") {
    Rig rig;
    rig.dir.Write("web/big.bin", std::string(1000003, 'x'));
    rig.dir.Write("web/empty.css", "");
    fs::create_symlink(rig.dir.path / "secret.txt", rig.dir.path / "web/link.txt");
    fs::create_symlink("../secret.txt", rig.dir.path / "web/link2.txt");
    fs::create_directory_symlink(rig.dir.path, rig.dir.path / "web/up");
    fs::create_symlink("index.html", rig.dir.path / "web/inside.html");
    REQUIRE(::mkfifo((rig.dir.path / "web/fifo").c_str(), 0600) == 0);

    const Response index = Get(rig, "/");
    CHECK(index.status == 200);
    CHECK(index.body == "<!DOCTYPE html>hello");
    for (const char* h : {"Content-Type: text/html", "Cache-Control: no-cache", "X-Content-Type-Options: nosniff",
                          "frame-ancestors 'none'", "default-src 'self'", "Content-Length: 20", "ws://127.0.0.1:"})
        CHECK(index.Has(h));
    CHECK(Get(rig, "/index.html?v=2").status == 200);
    // Older Safari needs ws: spelled out; CSP cannot name an IPv6 host.
    CHECK(index.Has("connect-src 'self' ws://" + rig.Host() + ";"));
    CHECK(Request(rig, "GET", "/", "", "[::1]:8080").Has("connect-src 'self' ws:;"));
    CHECK(Get(rig, "/js/app.js").Has("Content-Type: text/javascript"));
    CHECK(Get(rig, "/%6as/app.js").status == 200);
    CHECK(Get(rig, "/inside.html").status == 200);
    CHECK(Get(rig, "/empty.css").status == 200);
    CHECK(Get(rig, "/big.bin").body == std::string(1000003, 'x'));
    const Response head = Request(rig, "HEAD", "/");
    CHECK((head.status == 200 && head.body.empty() && head.Has("Content-Length: 20")));

    for (const char* bad : {"/../secret.txt", "/%2e%2e/secret.txt", "/..%2fsecret.txt", "/js/../../secret.txt",
                            "/link.txt", "/link2.txt", "/up/secret.txt", "/.hidden", "/js", "/js/", "//etc/passwd",
                            "/%2fetc/passwd", "/index.html%00.png", "/%", "/%zz", "/..%5csecret.txt", "/fifo",
                            "/nothing", "/api/nothing", "/%252e%252e/secret.txt"}) {
        INFO(bad);
        const Response r = Get(rig, bad);
        CHECK((r.status == 404 || r.status == 400));
        CHECK(r.body.find("secret") == std::string::npos);
    }
    CHECK(Request(rig, "POST", "/").status == 405);
    CHECK(Request(rig, "DELETE", "/snapshots/a.png").status == 405);
    CHECK(Request(rig, "GET", "http://127.0.0.1/").status == 400);
}

TEST_CASE("snapshots") {
    Rig rig;
    fs::create_symlink(rig.dir.path / "secret.txt", rig.dir.path / "snaps/link.png");
    fs::last_write_time(rig.dir.path / "snaps/a.png", fs::file_time_type::clock::now() - 1h);
    const Response list = Get(rig, "/api/snapshots");
    REQUIRE(list.status == 200);
    const json::array a = json::parse(list.body).as_array();
    REQUIRE(a.size() == 2);
    CHECK(a[0].at("name") == "b.png");
    CHECK(a[0].at("bytes") == 6);
    CHECK(a[1].at("name") == "a.png");
    CHECK(a[0].at("unix_ms").as_int64() > 1600000000000);
    const Response png = Get(rig, "/snapshots/a.png");
    CHECK((png.status == 200 && png.body == "PNG-A" && png.Has("Content-Type: image/png")));
    for (const char* bad : {"/snapshots/", "/snapshots/notes.txt", "/snapshots/link.png", "/snapshots/../secret.txt",
                            "/snapshots/..%2fsnaps%2fa.png", "/snapshots/.png", "/snapshots/none.png"})
        { INFO(bad); CHECK(Get(rig, bad).status == 404); }
    for (int i = 0; i < 210; ++i) rig.dir.Write("snaps/n" + std::to_string(i) + ".png", "x");
    CHECK(json::parse(Get(rig, "/api/snapshots").body).as_array().size() == 200);
}

TEST_CASE("state over HTTP") {
    Rig rig;
    MotionStatus m;
    m.state = MotionState::Armed;
    m.yaw.position = 0.25;
    m.active_source = SourceId::Web;
    rig.state.SetMotion(m);
    VisionStatus v;
    v.want_streaming = true;
    v.cameras.resize(2);
    v.cameras[0].name = "left";
    v.cameras[0].state = CameraState::Streaming;
    v.cameras[0].roi.offset_x = 12;
    rig.state.SetVision(v);
    json::value s;
    REQUIRE(Eventually([&] {
        s = json::parse(Get(rig, "/api/state").body);
        return s.at("motion").at("state") == "armed" && s.at("network").at("mode") == "wifi";
    }));
    CHECK(s.at("type") == "state");
    CHECK(s.at("motion").at("source") == "web");
    CHECK(s.at("motion").at("yaw").at("position") == 0.25);
    CHECK(s.at("vision").at("streaming") == true);
    CHECK(s.at("vision").at("cameras").at(0).at("roi").at("x") == 12);
    CHECK(s.at("vision").at("cameras").at(0).at("state") == "streaming");
    CHECK(s.at("control").at("yours") == false);
    CHECK(s.at("network").at("ssid") == "caf\xEF\xBF\xBD");
    CHECK(s.at("network").at("addresses").at(0).at("ip") == "192.168.50.2");
}

TEST_CASE("stop over HTTP") {
    Rig rig;
    CHECK(Request(rig, "POST", "/api/stop").status == 200);
    CHECK(Stopped(rig.motion));
    CHECK(Request(rig, "POST", "/api/stop", "Content-Length: 5\r\n").status == 200);  // body never comes
    CHECK(Stopped(rig.motion));
    CHECK(Request(rig, "POST", "/api/stop", "Origin: http://" + rig.Host() + "\r\n").status == 200);
    CHECK(Stopped(rig.motion));
    CHECK(Get(rig, "/api/stop").status == 405);
    CHECK_FALSE(Stopped(rig.motion));
}

TEST_CASE("host and origin are checked on every request") {
    Rig rig;
    const std::string own = "Origin: http://" + rig.Host() + "\r\n";
    for (const char* target : {"/", "/api/state", "/api/stop", "/ws", "/stream/left", "/snapshots/a.png"}) {
        INFO(target);
        const std::string method = std::string(target) == "/api/stop" ? "POST" : "GET";
        CHECK(Request(rig, method, target, "", "evil.com").status == 403);
        CHECK(Request(rig, method, target, "", "").status == 403);
        CHECK(Request(rig, method, target, "Host: pi\r\n").status == 403);
        CHECK(Request(rig, method, target, "Origin: http://evil.com\r\n").status == 403);
        CHECK(Request(rig, method, target, "Origin: null\r\n").status == 403);
        CHECK(Request(rig, method, target, "Origin:\r\n").status == 403);
        CHECK(Request(rig, method, target, own + "Origin: http://evil.com\r\n").status == 403);
    }
    CHECK_FALSE(Stopped(rig.motion));
    CHECK(Request(rig, "GET", "/", own).status == 200);
    CHECK(Request(rig, "GET", "/", "Origin: http://[::1]:8080\r\n", "[::1]:8080").status == 200);
    CHECK_FALSE(Ws(rig.port(), "http://evil.com", false).ok);
    CHECK_FALSE(Ws(rig.port(), "null", false).ok);
    CHECK(Ws(rig.port(), "http://" + rig.Host()).ok);
    CHECK(Get(rig, "/ws").status == 426);
}

TEST_CASE("bad HTTP") {
    Rig rig;
    const auto status = [&](const std::string& bytes) {
        Raw c(rig.port());
        c.Send(bytes);
        const std::string r = c.All();
        return r.size() > 12 ? r.substr(9, 3) : "none";
    };
    CHECK(status("garbage\r\n\r\n") == "400");
    CHECK(status("GET / HTTP/1.1\r\nHost: pi\r\nX: " + std::string(20000, 'a') + "\r\n\r\n") == "431");
    // A header that never ends is cut off.
    const auto start = Clock::now();
    Raw slow(rig.port(), 9);
    slow.Send("GET / HTTP/1.1\r\n");
    CHECK(slow.All().empty());
    CHECK(Clock::now() - start < 7s);
}

// --- video -----------------------------------------------------------------

TEST_CASE("video stream and single frames") {
    Rig rig;
    {
        Raw c(rig.port());
        c.Send("GET /stream/left HTTP/1.1\r\nHost: pi\r\n\r\n");
        std::string got;
        while (got.size() < 200000) {
            const std::string s = c.Recv();
            REQUIRE_FALSE(s.empty());
            got += s;
        }
        CHECK(got.find("multipart/x-mixed-replace; boundary=frame") != std::string::npos);
        CHECK(got.find("--frame\r\nContent-Type: image/jpeg\r\nContent-Length: 50000\r\n\r\nAAAA") != std::string::npos);
        CHECK(got.find("AAAA\r\n--frame\r\nContent-Type: image/jpeg\r\nContent-Length: 50000\r\nX-Frame: {\"t\":1}\r\n\r\nBBBB") != std::string::npos);
        CHECK(rig.video.viewers == 1);
    }
    CHECK(Eventually([&] { return rig.video.viewers == 0; }));
    CHECK(Get(rig, "/frame/left?t=123").status == 200);
    const Response f = Get(rig, "/frame/left");
    CHECK((f.status == 200 && f.body.size() == 50000 && f.Has("Content-Type: image/jpeg")));
    CHECK(Get(rig, "/stream/up").status == 404);
    CHECK(Get(rig, "/frame/").status == 404);
    const auto start = Clock::now();
    CHECK(Get(rig, "/frame/right").status == 503);
    CHECK(Clock::now() - start > 1500ms);
    CHECK(Clock::now() - start < 3500ms);
    CHECK(Eventually([&] { return rig.video.viewers == 0; }));
}

TEST_CASE("a page's new stream replaces the one its browser left open") {
    Rig rig;
    std::vector<Raw> v;
    const auto open = [&](const std::string& target) {
        v.emplace_back(rig.port());
        v.back().Send("GET " + target + " HTTP/1.1\r\nHost: pi\r\n\r\n");
        return v.back().Recv().find("200") != std::string::npos;
    };
    CHECK(open("/stream/left?viewer=b"));
    CHECK(open("/stream/right?viewer=a"));
    for (int i = 0; i < 10; ++i) CHECK(open("/stream/left?t=1&viewer=a"));
    CHECK(Eventually([&] { return rig.video.viewers == 3; }));  // the others are untouched
    CHECK(open("/stream/left"));
    CHECK_FALSE(open("/stream/left"));
}

TEST_CASE("viewers are limited and leave no trace") {
    Rig rig;
    rig.video.images = false;  // vanished viewers must be noticed without images too
    {
        std::vector<Raw> v;
        for (int i = 0; i < 8; ++i) {
            if (i == 4) CHECK(Get(rig, "/stream/left").status == 503);  // too many for one address
            v.emplace_back(rig.port(), 5, i < 4 ? "127.0.0.1" : "127.0.0.2");
            v.back().Send("GET /stream/left HTTP/1.1\r\nHost: pi\r\n\r\n");
            CHECK(v.back().Recv().find("200") != std::string::npos);
        }
        CHECK(Eventually([&] { return rig.video.viewers == 8; }));
        Raw other(rig.port(), 5, "127.0.0.3");
        other.Send("GET /stream/left HTTP/1.1\r\nHost: pi\r\n\r\n");
        CHECK(other.Recv().find("503") != std::string::npos);
        // Reloading a page: closing old streams makes room at once.
        for (int i = 0; i < 4; ++i) v[i].Close();
        for (int i = 0; i < 4; ++i) {
            v[i] = Raw(rig.port());
            v[i].Send("GET /stream/left?t=" + std::to_string(i) + " HTTP/1.1\r\nHost: pi\r\n\r\n");
            CHECK(v[i].Recv().find("200") != std::string::npos);
        }
    }
    CHECK(Eventually([&] { return rig.video.viewers == 0; }, 600ms));
    rig.video.images = true;
    CHECK(Eventually([&] { return Get(rig, "/frame/left").status == 200; }));
}

// --- WebSocket -------------------------------------------------------------

TEST_CASE("hello, state and logs") {
    Rig rig;
    LOG_INFO("test") << "before \"quoted\" \xff";
    Ws a(rig.port());
    CHECK(a.id != 0);
    const auto logged = [&](const char* level, const char* text) {
        for (int i = 0; i < 20; ++i) {
            const json::object log = a.NextOf("log");
            if (log.empty()) return false;
            for (const auto& e : log.at("entries").as_array())
                if (e.at("text") == text && e.at("level") == level && e.at("module") == "test") return true;
        }
        return false;
    };
    CHECK(logged("info", "before \"quoted\" \xEF\xBF\xBD"));
    LOG_WARN("test") << "after";
    CHECK(logged("warn", "after"));

    a.NextOf("state");
    const auto start = Clock::now();
    for (int i = 0; i < 10; ++i) REQUIRE_FALSE(a.NextOf("state").empty());
    const auto took = Clock::now() - start;
    CHECK(took > 350ms);   // one every 50 ms
    CHECK(took < 900ms);

    Ws b(rig.port());
    CHECK(b.id > a.id);
}

TEST_CASE("control is needed to move, not to stop") {
    Rig rig;
    Ws a(rig.port());
    for (const char* m : {R"("type":"arm")", R"("type":"home")", R"("type":"goto","yaw":0,"pitch":0)",
                          R"("type":"jog","yaw":1,"pitch":0)"})
        CHECK(a.Do(m) == "error: take control first");
    CHECK(rig.motion.Drain().empty());
    CHECK(a.Do(R"("type":"disarm")") == "");
    CHECK(Stopped(rig.motion));

    CHECK(a.Do(R"("type":"acquire")") == "");
    CHECK(a.Do(R"("type":"acquire")") == "");  // again: already ours
    CHECK(a.Do(R"("type":"arm")") == "");
    CHECK(a.Do(R"("type":"home")") == "");
    CHECK(a.Do(R"("type":"goto","yaw":0.1,"pitch":-0.2)") == "");
    const auto q = rig.motion.Drain();
    REQUIRE(q.size() == 3);
    CHECK((q[0].type == Cmd::Arm && q[0].source == SourceId::Web));
    CHECK(q[1].type == Cmd::Home);
    CHECK((q[2].type == Cmd::Goto && q[2].yaw_rev == 0.1 && q[2].pitch_rev == -0.2));
    CHECK(a.Do(R"("type":"ping")") == "");
    CHECK(a.Do(R"("type":"release")") == "");
    CHECK(rig.source.holder() == 0);
    CHECK(a.Do(R"("type":"arm")") != "");
}

TEST_CASE("messages are handled in order") {
    Rig rig;
    Ws a(rig.port());
    CHECK(a.Do(R"("type":"acquire")") == "");
    for (int i = 0; i < 50; ++i) {
        a.Send(R"({"type":"arm"})");
        a.Send(R"({"type":"disarm"})");
    }
    CHECK(a.Do(R"("type":"ping")") == "");
    const auto q = rig.motion.Drain();
    REQUIRE(q.size() == 100);
    for (size_t i = 0; i < q.size(); ++i) CHECK(q[i].type == (i % 2 ? Cmd::Disarm : Cmd::Arm));
}

TEST_CASE("handing over control") {
    Rig rig;
    Ws a(rig.port()), b(rig.port());
    CHECK(a.Do(R"("type":"acquire")") == "");
    CHECK(b.Do(R"("type":"acquire")") == "error: another browser has control");
    CHECK(b.Do(R"("type":"disarm")") == "");  // works anyway
    CHECK(Stopped(rig.motion));
    CHECK(a.Do(R"("type":"jog","yaw":1,"pitch":0)") == "");
    CHECK(b.Do(R"("type":"acquire","force":true)") == "");
    CHECK_FALSE(rig.source.Read(Clock::now()).moving());
    CHECK(a.Do(R"("type":"jog","yaw":1,"pitch":0)") == "error: take control first");
    CHECK(a.Do(R"("type":"arm")") != "");
    uint64_t holder = 0;
    CHECK_FALSE(a.Yours(&holder));
    CHECK(holder == b.id);
    CHECK(b.Yours());
    b.Drop();
    CHECK(Eventually([&] { return rig.source.holder() == 0; }, 500ms));
    CHECK(a.Do(R"("type":"acquire")") == "");
    CHECK(rig.motion.Drain().empty());
}

TEST_CASE("jog stops when messages stop") {
    Rig rig;
    Ws a(rig.port());
    CHECK(a.Do(R"("type":"acquire")") == "");
    CHECK(a.Do(R"("type":"jog","yaw":1,"pitch":-1)") == "");
    const auto sent = Clock::now();
    CHECK(rig.source.Read(Clock::now()).yaw_vel > 0);
    REQUIRE(Eventually([&] { return !rig.source.Read(Clock::now()).moving(); }, 1000ms));
    CHECK(Clock::now() - sent > 200ms);
    CHECK(Clock::now() - sent < 450ms);
    CHECK(rig.source.Read(Clock::now()).connected);
    a.Send(R"({"type":"jog","yaw":1,"pitch":"x"})");  // invalid: must not refresh anything
    a.Do(R"("type":"ping")");
    CHECK_FALSE(rig.source.Read(Clock::now()).moving());
}

TEST_CASE("a client that goes silent is closed, pings keep it") {
    Rig rig;
    Ws a(rig.port());
    CHECK(a.Do(R"("type":"acquire")") == "");
    for (int i = 0; i < 6; ++i) {
        std::this_thread::sleep_for(500ms);
        a.Send(R"({"type":"ping"})");
        CHECK(rig.source.holder() == a.id);
    }
    // The connection stays open and answers WebSocket pings, but sends nothing.
    const auto start = Clock::now();
    while (rig.source.holder() == a.id && Clock::now() - start < 4s) a.Next(50ms);
    CHECK(Clock::now() - start > 1700ms);
    CHECK(Clock::now() - start < 2500ms);
    // What it sent during an outage must do nothing any more.
    a.Send(R"({"type":"acquire","force":false})");
    a.Send(R"({"type":"arm"})");
    while (!a.closed && Clock::now() - start < 6s) a.Next(50ms);
    CHECK(a.closed);
    CHECK(rig.source.holder() == 0);
    for (const auto& c : rig.motion.Drain()) CHECK(c.type != Cmd::Arm);
}

TEST_CASE("a client that never said anything may just listen") {
    Rig rig;
    Ws a(rig.port());
    const auto start = Clock::now();
    while (Clock::now() - start < 3s) a.Next(50ms);
    CHECK_FALSE(a.closed);
}

TEST_CASE("commands that were held up on the way are not obeyed") {
    Rig rig;
    Ws a(rig.port());
    const auto start = Clock::now();
    const auto at = [&](int ago_ms) {      // some clock of its own
        return ",\"t\":" + std::to_string(5000 + std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - start).count() - ago_ms);
    };
    CHECK(a.Do("\"type\":\"ping\"" + at(0)) == "");
    const std::string late = "error: arrived too late, try again";
    CHECK(a.Do("\"type\":\"acquire\"" + at(900)) == late);
    CHECK(rig.source.holder() == 0);
    CHECK(a.Do("\"type\":\"acquire\"" + at(100)) == "");
    CHECK(a.Do("\"type\":\"arm\"" + at(900)) == late);
    CHECK(a.Do("\"type\":\"aim\",\"yaw\":0.1,\"pitch\":0" + at(900)) == late);
    CHECK(a.Do("\"type\":\"trigger\",\"value\":1" + at(900)) == late);
    CHECK(rig.source.Read(Clock::now()).trigger == 0);
    CHECK(a.Do("\"type\":\"trigger\",\"value\":1" + at(0)) == "");
    CHECK(rig.source.Read(Clock::now()).trigger == 1);
    CHECK(a.Do("\"type\":\"trigger\",\"value\":0" + at(900)) == "");   // letting go always counts
    CHECK(rig.source.Read(Clock::now()).trigger == 0);
    CHECK(rig.motion.Drain().empty());
    a.Send("{\"type\":\"disarm\"" + at(900) + "}");
    CHECK(Eventually([&] { return Stopped(rig.motion); }));
    CHECK(a.Do("\"type\":\"arm\",\"t\":\"x\"") == "error: 't' must be a number");
}

TEST_CASE("lateness finds its way back after the sender's clock stood still") {
    using turret::web::Lateness;
    Lateness l;
    const Lateness::Clock::time_point t0{1000s};
    CHECK(l.Of(0, t0) == 0);
    CHECK(l.Of(1000, t0 + 1500ms) == 500);
    double last = 0;
    for (int i = 0; i < 50; ++i) last = l.Of(1000 + 500 * i, t0 + 2500ms + 500ms * i);   // 1.5 s behind from now on
    CHECK(last == 0);
}

TEST_CASE("a queued command renews control, and a refusal shows as a fault") {
    Rig rig;
    Ws a(rig.port());
    CHECK(a.Do(R"("type":"acquire")") == "");
    std::this_thread::sleep_for(1400ms);
    CHECK(a.Do(R"("type":"arm")") == "");
    std::this_thread::sleep_for(1100ms);  // over 2 s since acquire
    CHECK(rig.source.Read(Clock::now()).connected);
    MotionStatus m;
    m.state = MotionState::Safe;
    m.fault = "arm refused: yaw offline";
    rig.state.SetMotion(m);
    CHECK(Eventually([&] {
        const json::object s = a.NextOf("state");
        return s.at("motion").at("state") == "safe" && s.at("motion").at("fault") == "arm refused: yaw offline";
    }));
}

TEST_CASE("half-open and stalled clients are closed") {
    Rig rig;
    const auto before = RecentLogs(0, 1);
    const uint64_t seq = before.empty() ? 0 : before.back().seq;
    Ws a(rig.port());
    CHECK(a.Do(R"("type":"acquire")") == "");
    // Never reads again, so it does not even answer pings.
    std::this_thread::sleep_for(3s);
    CHECK(rig.source.holder() == 0);
    bool gone = false;
    for (int i = 0; i < 100 && !gone; ++i) {
        std::this_thread::sleep_for(100ms);
        for (const auto& e : RecentLogs(seq)) gone = gone || e.text == "browser " + std::to_string(a.id) + " disconnected";
    }
    CHECK(gone);
}

TEST_CASE("camera and network messages") {
    Rig rig;
    Ws a(rig.port());
    CHECK(a.Do(R"("type":"stream","on":true)") == "");
    CHECK(a.Do(R"("type":"camera","camera":"right","settings":{"width":640,"height":480,"gain_db":3})") == "");
    CHECK(a.Do(R"("type":"preset","name":"fast")") == "");
    CHECK(a.Do(R"("type":"preset","name":"nope")") == "error: no such preset");
    CHECK(a.Do(R"("type":"preset","name":"throw")") == "error: boom");
    CHECK(a.Do(R"("type":"preset_save","name":"x")") == "");
    CHECK(a.Do(R"("type":"preset_delete","name":"x")") == "");
    CHECK(a.Do(R"("type":"snapshot")") == "");
    CHECK(rig.cameras.Calls() == std::vector<std::string>{"on", "settings:right", "preset:fast", "preset:nope",
                                                          "preset:throw", "save:x", "delete:x", "snapshot"});
    CHECK((rig.cameras.last.width == 640 && rig.cameras.last.gain_db == 3.0 && !rig.cameras.last.exposure_us));
    CHECK(a.Do(R"("type":"hotspot","on":true)") == "");
    CHECK(rig.network.hotspot == 1);
    CHECK(a.Do(R"("type":"hotspot","on":false)") == "error: no known network");
}

TEST_CASE("without cameras, video or network") {
    Rig rig(false);
    Ws a(rig.port());
    for (const char* m : {R"("type":"stream","on":true)", R"("type":"snapshot")", R"("type":"preset","name":"x")",
                          R"("type":"camera","camera":"","settings":{"width":1})"})
        CHECK(a.Do(m) == "error: cameras are not available");
    CHECK(a.Do(R"("type":"hotspot","on":true)") == "error: network control is not available");
    CHECK(Get(rig, "/stream/left").status == 503);
    CHECK(Get(rig, "/frame/left").status == 503);
    CHECK(json::parse(Get(rig, "/api/state").body).at("network").at("available") == false);
    CHECK(a.Do(R"("type":"disarm")") == "");
}

TEST_CASE("bad messages") {
    Rig rig;
    Ws a(rig.port());
    CHECK(a.Do(R"("type":"fly")") == "error: unknown message type");
    CHECK(a.Do(R"("type":"stream","on":"yes")") == "error: 'on' must be true or false");
    a.Send("not json");
    a.Send("{\"type\":\"arm\",\"x\":" + std::string(3000, '['));
    a.Send("\"disarm\"");
    CHECK(a.Do(R"("type":"ping")") == "");  // still connected
    CHECK(rig.motion.Drain().empty());
    CHECK(a.Do(R"("type":"acquire")") == "");
    a.Send("{\"type\":\"ping\",\"x\":\"" + std::string(20000, 'x') + "\"}");  // over the size limit
    CHECK(Eventually([&] { return rig.source.holder() == 0; }, 1000ms));
    CHECK(a.NextOf("nothing", 2000ms).empty());
    CHECK(a.closed);
}

TEST_CASE("a flood is refused, but a stop in it is not") {
    Rig rig;
    Ws a(rig.port());
    CHECK(a.Do(R"("type":"acquire")") == "");
    for (int i = 0; i < 3000; ++i) a.Send(R"({"type":"home"})");
    a.Send(R"({"type":"disarm"})");
    size_t homes = 0;
    bool stopped = false;
    REQUIRE(Eventually([&] {
        for (const auto& c : rig.motion.Drain()) { homes += c.type == Cmd::Home; stopped = stopped || c.type == Cmd::Disarm; }
        return stopped;
    }));
    CHECK(homes < 2000);
}

// --- stopping under bad conditions -----------------------------------------

TEST_CASE("stop does not wait for slow dependencies or stalled clients") {
    Rig rig;
    rig.cameras.gate.Close();
    rig.network.gate.Close();
    rig.dir.Write("web/huge.bin", std::string(20000000, 'x'));
    Ws a(rig.port());
    CHECK(a.Do(R"("type":"acquire")") == "");
    for (int i = 0; i < 30; ++i) a.Send(R"({"type":"snapshot"})");
    a.Send(R"({"type":"hotspot","on":true})");
    std::vector<Raw> stalled;  // ask for a lot and never read
    for (int i = 0; i < 6; ++i) {
        stalled.emplace_back(rig.port());
        stalled.back().Send(std::string("GET ") + (i % 2 ? "/stream/left" : "/huge.bin") + " HTTP/1.1\r\nHost: pi\r\n\r\n");
    }
    std::this_thread::sleep_for(300ms);
    rig.motion.Drain();
    auto start = Clock::now();
    a.Send(R"({"type":"disarm"})");
    REQUIRE(Eventually([&] { return Stopped(rig.motion); }));
    CHECK(Clock::now() - start < 200ms);
    CHECK(a.Do(R"("type":"jog","yaw":1,"pitch":0)") == "");
    start = Clock::now();
    CHECK(Request(rig, "POST", "/api/stop").status == 200);
    CHECK(Clock::now() - start < 300ms);
    CHECK(Stopped(rig.motion));
}

TEST_CASE("one browser with streams, a stalled WebSocket and a STOP") {
    Rig rig;
    Ws stalled(rig.port());  // never reads
    std::vector<Raw> streams;
    for (int i = 0; i < 4; ++i) {
        streams.emplace_back(rig.port());
        streams.back().Send("GET /stream/left?t=1 HTTP/1.1\r\nHost: pi\r\n\r\n");
    }
    std::atomic<bool> done{false};
    std::vector<std::thread> readers;
    for (Raw& s : streams) readers.emplace_back([&] { while (!done && !s.Recv().empty()) {} });
    std::this_thread::sleep_for(200ms);
    for (int i = 0; i < 20; ++i) {
        const auto start = Clock::now();
        CHECK(Request(rig, "POST", "/api/stop").status == 200);
        CHECK(Stopped(rig.motion));  // queued before the reply
        CHECK(Clock::now() - start < 150ms);
    }
    done = true;
    for (auto& t : readers) t.join();
}

TEST_CASE("state arrives without gaps while others are slow") {
    Rig rig;
    rig.network.gate.Close();
    rig.cameras.gate.Close();
    Ws stalled(rig.port()), a(rig.port());
    a.Send(R"({"type":"snapshot"})");
    Raw stream(rig.port());
    stream.Send("GET /stream/left HTTP/1.1\r\nHost: pi\r\n\r\n");
    a.NextOf("state");
    const auto start = Clock::now();
    auto last = start;
    std::chrono::steady_clock::duration gap{};
    for (int i = 0; i < 30; ++i) {
        REQUIRE_FALSE(a.NextOf("state").empty());
        gap = std::max(gap, Clock::now() - last);
        last = Clock::now();
    }
    CHECK(gap < 500ms);
    CHECK(last - start > 1250ms);
    CHECK(last - start < 1900ms);
}

TEST_CASE("blocked logging holds up neither state nor a stop") {
    Rig rig;
    Ws a(rig.port());
    CHECK(a.Do(R"("type":"acquire")") == "");
    // stderr becomes a full pipe, so the next Log() blocks holding its lock.
    int pipe_fd[2];
    REQUIRE(::pipe(pipe_fd) == 0);
    const int saved = ::dup(2);
    ::fcntl(pipe_fd[1], F_SETFL, O_NONBLOCK);
    const std::string junk(4096, 'x');
    while (::write(pipe_fd[1], junk.data(), junk.size()) > 0) {}
    ::fcntl(pipe_fd[1], F_SETFL, 0);
    ::dup2(pipe_fd[1], 2);
    std::thread logger([] { LOG_INFO("test") << "stuck"; });
    std::this_thread::sleep_for(300ms);

    const auto start = Clock::now();
    int states = 0;
    for (; states < 10 && !a.NextOf("state", 1000ms).empty(); ++states) {}
    const auto took = Clock::now() - start;
    const std::string disarm = a.Do(R"("type":"disarm")");
    const int stop = Request(rig, "POST", "/api/stop").status;
    const auto commands = rig.motion.Drain().size();

    ::dup2(saved, 2);
    ::close(pipe_fd[1]);
    char sink[65536];
    while (::read(pipe_fd[0], sink, sizeof(sink)) > 0) {}
    ::close(pipe_fd[0]);
    ::close(saved);
    logger.join();
    CHECK(states == 10);
    CHECK(took < 1800ms);
    CHECK(disarm == "");
    CHECK(stop == 200);
    CHECK(commands == 2);
}

TEST_CASE("stop works at the connection limit") {
    Rig rig;
    std::vector<std::unique_ptr<Ws>> clients;
    for (int i = 0; i < 48; ++i) clients.push_back(std::make_unique<Ws>(rig.port()));
    CHECK(Get(rig, "/").status == 503);
    CHECK_FALSE(Ws(rig.port(), "", false).ok);
    CHECK(Request(rig, "POST", "/api/stop").status == 200);
    CHECK(Stopped(rig.motion));
    // Also when somebody holds the spare connections open without a request.
    std::vector<Raw> idle;
    for (int i = 0; i < 40; ++i) {
        idle.emplace_back(rig.port());
        REQUIRE(idle.back().connected());
        idle.back().Send("GET / HT");
    }
    CHECK(Request(rig, "POST", "/api/stop").status == 200);
    CHECK(Stopped(rig.motion));
    clients[47]->Send(R"({"type":"disarm"})");
    CHECK(Eventually([&] { return Stopped(rig.motion); }));
    clients.clear();
    CHECK(Eventually([&] { return Get(rig, "/").status == 200; }));
}

TEST_CASE("shutting down with everything open") {
    Rig rig;
    rig.video.images = false;
    Ws a(rig.port());
    CHECK(a.Do(R"("type":"acquire")") == "");
    std::vector<Raw> open;
    for (int i = 0; i < 9; ++i) {
        open.emplace_back(rig.port(), 5, i % 2 ? "127.0.0.1" : "127.0.0.2");
        open.back().Send(i == 0 ? "GET / HT" : "GET /stream/left HTTP/1.1\r\nHost: pi\r\n\r\n");
    }
    REQUIRE(Eventually([&] { return rig.video.viewers == 8; }));
    const auto start = Clock::now();
    rig.server->Stop();
    CHECK(Clock::now() - start < 1s);
    CHECK(rig.video.viewers == 0);
    CHECK(rig.source.holder() == 0);
    rig.server->Stop();
    CHECK(a.NextOf("nothing").empty());
    CHECK(a.closed);
    CHECK_FALSE(Raw(rig.port()).connected());
}

TEST_CASE("port in use, bad address, restart") {
    Rig rig;
    WebConfig c;
    c.bind = "127.0.0.1";
    c.port = rig.port();
    web::ServerDeps d;
    d.state = &rig.state;
    d.motion = &rig.motion;
    d.source = &rig.source;
    web::Server second(c, d);
    std::string error;
    CHECK_FALSE(second.Start(&error));
    CHECK(error.find(std::to_string(c.port)) != std::string::npos);
    { Ws a(rig.port()); }  // leaves a connection in TIME_WAIT
    rig.server->Stop();
    CHECK(second.Start(&error));
    CHECK(Request(rig, "POST", "/api/stop").status == 200);
    CHECK_FALSE(second.Start(&error));
    CHECK(Request(rig, "POST", "/api/stop").status == 200);  // a second Start() must not disturb it
    second.Stop();
    c.bind = "nonsense";
    CHECK_FALSE(web::Server(c, d).Start(&error));
}
