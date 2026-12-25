#include "http_util.h"

#include <arpa/inet.h>
#include <dirent.h>
#include <fcntl.h>
#include <linux/openat2.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <algorithm>
#include <map>

namespace turret::web {
namespace {

char Lower(char c) { return c >= 'A' && c <= 'Z' ? static_cast<char>(c + 32) : c; }
bool IsDigit(char c) { return c >= '0' && c <= '9'; }

bool ValidName(const std::string& host) {
    if (host.empty() || host.size() > 253) return false;
    size_t labels = 0, start = 0;
    while (true) {
        const size_t dot = host.find('.', start);
        const std::string label = host.substr(start, dot == std::string::npos ? dot : dot - start);
        if (label.empty() || label.size() > 63) return false;
        for (char c : label)
            if (!IsDigit(c) && !(c >= 'a' && c <= 'z') && c != '-' && c != '_') return false;
        ++labels;
        if (dot == std::string::npos) return labels == 1 || label == "local";
        start = dot + 1;
    }
}

int HexValue(char c) {
    if (IsDigit(c)) return c - '0';
    c = Lower(c);
    return c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1;
}

}  // namespace

std::string Authority::ToString() const {
    return (ipv6 ? "[" + host + "]" : host) + (port == 80 ? "" : ":" + std::to_string(port));
}

std::optional<Authority> ParseAuthority(std::string_view text) {
    Authority a;
    std::string_view port;
    bool has_port = false;
    if (!text.empty() && text[0] == '[') {
        const size_t end = text.find(']');
        if (end == std::string_view::npos) return std::nullopt;
        in6_addr addr{};
        char canonical[INET6_ADDRSTRLEN];
        if (inet_pton(AF_INET6, std::string(text.substr(1, end - 1)).c_str(), &addr) != 1) return std::nullopt;
        inet_ntop(AF_INET6, &addr, canonical, sizeof(canonical));
        a.host = canonical;
        a.ipv6 = true;
        const std::string_view rest = text.substr(end + 1);
        if (!rest.empty()) {
            if (rest[0] != ':') return std::nullopt;
            port = rest.substr(1);
            has_port = true;
        }
    } else {
        const size_t colon = text.find(':');
        for (char c : text.substr(0, colon)) a.host += Lower(c);
        if (colon != std::string_view::npos) { port = text.substr(colon + 1); has_port = true; }
        in_addr addr{};
        if (inet_pton(AF_INET, a.host.c_str(), &addr) != 1 && !ValidName(a.host)) return std::nullopt;
    }
    if (has_port) {
        if (port.empty() || port.size() > 5 || !std::all_of(port.begin(), port.end(), IsDigit)) return std::nullopt;
        a.port = std::stoi(std::string(port));
        if (a.port < 1 || a.port > 65535) return std::nullopt;
    }
    return a;
}

bool OriginMatches(std::string_view origin, const Authority& host) {
    constexpr std::string_view kScheme = "http://";
    if (origin.size() <= kScheme.size()) return false;
    for (size_t i = 0; i < kScheme.size(); ++i)
        if (Lower(origin[i]) != kScheme[i]) return false;
    const auto a = ParseAuthority(origin.substr(kScheme.size()));
    return a && *a == host;
}

std::optional<std::string> DecodePath(std::string_view target) {
    if (target.empty() || target[0] != '/') return std::nullopt;
    target = target.substr(0, target.find_first_of("?#"));
    std::string out;
    for (size_t i = 0; i < target.size(); ++i) {
        char c = target[i];
        if (c == '%') {
            if (i + 2 >= target.size()) return std::nullopt;
            const int hi = HexValue(target[i + 1]), lo = HexValue(target[i + 2]);
            if (hi < 0 || lo < 0) return std::nullopt;
            c = static_cast<char>(hi * 16 + lo);
            i += 2;
        }
        if (static_cast<unsigned char>(c) < 0x20 || c == 0x7f || c == '\\') return std::nullopt;
        out += c;
    }
    return out;
}

std::string QueryValue(std::string_view target, std::string_view key) {
    const size_t q = target.find('?');
    std::string_view rest = q == std::string_view::npos ? std::string_view() : target.substr(q + 1);
    while (!rest.empty()) {
        const std::string_view part = rest.substr(0, rest.find('&'));
        rest.remove_prefix(std::min(rest.size(), part.size() + 1));
        if (part.size() > key.size() && part.substr(0, key.size()) == key && part[key.size()] == '=')
            return std::string(part.substr(key.size() + 1));
    }
    return {};
}

std::optional<std::string> StaticFile(const std::string& path) {
    if (path == "/") return "index.html";
    if (path.size() < 2 || path[0] != '/') return std::nullopt;
    for (size_t i = 0; i < path.size(); ++i)
        if (path[i] == '/' && (i + 1 == path.size() || path[i + 1] == '/' || path[i + 1] == '.')) return std::nullopt;
    return path.substr(1);
}

bool IsSnapshotName(std::string_view name) {
    if (name.size() < 5 || name.size() > 255 || name[0] == '.' || name.substr(name.size() - 4) != ".png") return false;
    return std::all_of(name.begin(), name.end(), [](char c) {
        return IsDigit(c) || (Lower(c) >= 'a' && Lower(c) <= 'z') || c == '.' || c == '_' || c == '-';
    });
}

const char* ContentType(const std::string& file) {
    static const std::map<std::string, const char*> types = {
        {"html", "text/html; charset=utf-8"}, {"css", "text/css; charset=utf-8"},
        {"js", "text/javascript; charset=utf-8"}, {"mjs", "text/javascript; charset=utf-8"},
        {"json", "application/json"}, {"map", "application/json"},
        {"webmanifest", "application/manifest+json"}, {"txt", "text/plain; charset=utf-8"},
        {"svg", "image/svg+xml"}, {"png", "image/png"}, {"jpg", "image/jpeg"}, {"jpeg", "image/jpeg"},
        {"gif", "image/gif"}, {"webp", "image/webp"}, {"ico", "image/x-icon"},
        {"woff", "font/woff"}, {"woff2", "font/woff2"}};
    const size_t dot = file.find_last_of("./");
    if (dot == std::string::npos || file[dot] == '/') return "application/octet-stream";
    std::string ext = file.substr(dot + 1);
    std::transform(ext.begin(), ext.end(), ext.begin(), Lower);
    const auto it = types.find(ext);
    return it == types.end() ? "application/octet-stream" : it->second;
}

int OpenBeneath(const std::string& dir, const std::string& relative, bool follow_links, uint64_t* size) {
    if (dir.empty()) return -1;
    const int dir_fd = ::open(dir.c_str(), O_PATH | O_DIRECTORY | O_CLOEXEC);
    if (dir_fd < 0) return -1;
    // The kernel checks every step, so there is no window between checking a
    // path and opening it. O_NONBLOCK: opening a FIFO must not hang.
    open_how how{};
    how.flags = O_RDONLY | O_CLOEXEC | O_NONBLOCK;
    how.resolve = RESOLVE_BENEATH | RESOLVE_NO_MAGICLINKS;
    if (!follow_links) how.resolve |= RESOLVE_NO_SYMLINKS;
    const int fd = static_cast<int>(::syscall(SYS_openat2, dir_fd, relative.c_str(), &how, sizeof(how)));
    ::close(dir_fd);
    if (fd < 0) return -1;
    struct stat st{};
    if (::fstat(fd, &st) != 0 || !S_ISREG(st.st_mode)) { ::close(fd); return -1; }
    *size = static_cast<uint64_t>(st.st_size);
    return fd;
}

std::vector<SnapshotInfo> ListSnapshots(const std::string& dir, size_t max) {
    std::vector<SnapshotInfo> out;
    DIR* d = dir.empty() ? nullptr : ::opendir(dir.c_str());
    if (!d) return out;
    while (const dirent* e = ::readdir(d)) {
        struct stat st{};
        if (!IsSnapshotName(e->d_name) ||
            ::fstatat(::dirfd(d), e->d_name, &st, AT_SYMLINK_NOFOLLOW) != 0 || !S_ISREG(st.st_mode)) continue;
        out.push_back({e->d_name, static_cast<uint64_t>(st.st_size),
                       static_cast<int64_t>(st.st_mtim.tv_sec) * 1000 + st.st_mtim.tv_nsec / 1000000});
    }
    ::closedir(d);
    std::sort(out.begin(), out.end(), [](const SnapshotInfo& a, const SnapshotInfo& b) {
        return a.unix_ms != b.unix_ms ? a.unix_ms > b.unix_ms : a.name > b.name;
    });
    if (out.size() > max) out.resize(max);
    return out;
}

std::string ValidUtf8(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (size_t i = 0; i < s.size();) {
        const auto byte = [&](size_t k) { return static_cast<unsigned char>(s[k]); };
        const unsigned char c = byte(i);
        const size_t len = c < 0x80 ? 1 : c >= 0xC2 && c < 0xE0 ? 2 : c >= 0xE0 && c < 0xF0 ? 3 : c >= 0xF0 && c < 0xF5 ? 4 : 0;
        bool ok = len != 0 && i + len <= s.size();
        for (size_t k = 1; ok && k < len; ++k) ok = (byte(i + k) & 0xC0) == 0x80;
        if (ok && len > 2) {  // overlong forms, surrogates, above U+10FFFF
            const unsigned char n = byte(i + 1);
            ok = !(c == 0xE0 && n < 0xA0) && !(c == 0xED && n > 0x9F) && !(c == 0xF0 && n < 0x90) && !(c == 0xF4 && n > 0x8F);
        }
        if (ok) { out.append(s.substr(i, len)); i += len; }
        else { out += "\xEF\xBF\xBD"; ++i; }
    }
    return out;
}

}  // namespace turret::web
