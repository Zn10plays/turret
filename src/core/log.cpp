#include "turret/core/log.h"

#include <chrono>
#include <cstdio>
#include <deque>
#include <mutex>

namespace turret {
namespace {
constexpr size_t kMaxEntries = 500;
std::mutex g_mutex;
std::deque<LogEntry> g_entries;
uint64_t g_seq = 0;
}  // namespace

const char* ToString(LogLevel level) {
    switch (level) {
        case LogLevel::Info: return "info";
        case LogLevel::Warn: return "warn";
        case LogLevel::Error: return "error";
    }
    return "?";
}

void Log(LogLevel level, const std::string& module, const std::string& text) {
    using namespace std::chrono;
    LogEntry e;
    e.unix_ms = duration_cast<milliseconds>(system_clock::now().time_since_epoch()).count();
    e.level = level;
    e.module = module;
    e.text = text;
    std::lock_guard<std::mutex> lock(g_mutex);
    e.seq = ++g_seq;
    std::fprintf(stderr, "[%s] %s: %s\n", ToString(level), module.c_str(), text.c_str());
    g_entries.push_back(std::move(e));
    if (g_entries.size() > kMaxEntries) g_entries.pop_front();
}

std::vector<LogEntry> RecentLogs(uint64_t after_seq, size_t max) {
    std::lock_guard<std::mutex> lock(g_mutex);
    std::vector<LogEntry> out;
    for (const auto& e : g_entries) if (e.seq > after_seq) out.push_back(e);
    if (out.size() > max) out.erase(out.begin(), out.end() - static_cast<long>(max));
    return out;
}

}  // namespace turret
