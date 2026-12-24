#pragma once
// Logging. Lines go to stderr (journald when run as a service) and to a small
// ring buffer that the web UI's log panel reads. Thread-safe.
//
//   LOG_INFO("camera") << "opened " << serial;

#include <cstdint>
#include <sstream>
#include <string>
#include <vector>

namespace turret {

enum class LogLevel { Info, Warn, Error };
const char* ToString(LogLevel level);

struct LogEntry {
    uint64_t seq = 0;       // increases by 1 per entry
    int64_t unix_ms = 0;
    LogLevel level = LogLevel::Info;
    std::string module;
    std::string text;
};

void Log(LogLevel level, const std::string& module, const std::string& text);
// Entries with seq > after_seq that are still buffered (oldest first).
std::vector<LogEntry> RecentLogs(uint64_t after_seq = 0, size_t max = 200);

class LogLine {
public:
    LogLine(LogLevel level, const char* module) : level_(level), module_(module) {}
    ~LogLine() { Log(level_, module_, os_.str()); }
    template <typename T>
    LogLine& operator<<(const T& v) { os_ << v; return *this; }

private:
    LogLevel level_;
    const char* module_;
    std::ostringstream os_;
};

}  // namespace turret

#define LOG_INFO(module) ::turret::LogLine(::turret::LogLevel::Info, module)
#define LOG_WARN(module) ::turret::LogLine(::turret::LogLevel::Warn, module)
#define LOG_ERROR(module) ::turret::LogLine(::turret::LogLevel::Error, module)
