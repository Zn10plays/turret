#pragma once
// Request checks and file access for the web server. No Boost here, so it is
// cheap to include and to test.

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace turret::web {

// "host[:port]", normalised so that two spellings of the same address compare
// equal. Only hosts we answer to: IP literals, single-label names, *.local.
// Anything else could be a public DNS name pointed at us (DNS rebinding).
struct Authority {
    std::string host;   // lower case; IPv6 without brackets
    int port = 80;
    bool ipv6 = false;
    bool operator==(const Authority& o) const { return host == o.host && port == o.port && ipv6 == o.ipv6; }
    std::string ToString() const;
};
std::optional<Authority> ParseAuthority(std::string_view text);
bool OriginMatches(std::string_view origin, const Authority& host);

// Request target -> decoded path without the query. nullopt if malformed.
std::optional<std::string> DecodePath(std::string_view target);
// Value of `key` in the query as it is, not decoded; empty if there is none.
std::string QueryValue(std::string_view target, std::string_view key);
// Decoded path -> path relative to web.root ("/" -> index.html). nullopt for
// anything with empty, "..", or hidden segments.
std::optional<std::string> StaticFile(const std::string& path);
bool IsSnapshotName(std::string_view name);
const char* ContentType(const std::string& file);

// Open a regular file that really is inside dir. -1 if there is none.
int OpenBeneath(const std::string& dir, const std::string& relative, bool follow_links, uint64_t* size);

struct SnapshotInfo { std::string name; uint64_t bytes = 0; int64_t unix_ms = 0; };
std::vector<SnapshotInfo> ListSnapshots(const std::string& dir, size_t max);

// Browsers drop a WebSocket on invalid UTF-8, and SSIDs, camera strings and
// logs can hold any bytes: replace what is invalid.
std::string ValidUtf8(std::string_view text);

}  // namespace turret::web
