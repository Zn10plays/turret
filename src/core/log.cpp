#include "turret/core/log.h"

#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <mutex>
#include <thread>

namespace turret {
namespace {

constexpr size_t kMaxEntries = 500;

// stderr is written from its own thread: Log() is also called by the motion
// thread, which must never wait for a slow terminal or journal.
class Logger {
public:
    // Never destroyed, so logging during shutdown stays safe.
    static Logger& Get() {
        static Logger* l = [] {
            auto* p = new Logger;
            std::atexit([] { Get().Flush(); });
            return p;
        }();
        return *l;
    }

    void Add(LogEntry e) {
        {
            std::lock_guard<std::mutex> lock(m_);
            e.seq = ++seq_;
            entries_.push_back(e);
            if (entries_.size() > kMaxEntries) entries_.pop_front();
            if (pending_.size() < kMaxEntries) pending_.push_back(std::move(e));
            else ++lost_;
        }
        cv_.notify_all();
    }

    std::vector<LogEntry> Recent(uint64_t after_seq, size_t max) {
        std::lock_guard<std::mutex> lock(m_);
        std::vector<LogEntry> out;
        for (const auto& e : entries_) if (e.seq > after_seq) out.push_back(e);
        if (out.size() > max) out.erase(out.begin(), out.end() - static_cast<long>(max));
        return out;
    }

    void Flush() {
        std::unique_lock<std::mutex> lock(m_);
        cv_.wait_for(lock, std::chrono::milliseconds(500), [&] { return pending_.empty() && !writing_; });
    }

private:
    Logger() { std::thread(&Logger::Write, this).detach(); }

    void Write() {
        std::unique_lock<std::mutex> lock(m_);
        while (true) {
            cv_.wait(lock, [&] { return !pending_.empty(); });
            std::deque<LogEntry> batch;
            batch.swap(pending_);
            const size_t lost = lost_;
            lost_ = 0;
            writing_ = true;
            lock.unlock();
            for (const auto& e : batch) {
                std::fprintf(stderr, "[%s] %s: %s\n", ToString(e.level), e.module.c_str(), e.text.c_str());
            }
            if (lost) std::fprintf(stderr, "[warn] log: %zu lines lost\n", lost);
            lock.lock();
            writing_ = false;
            cv_.notify_all();
        }
    }

    std::mutex m_;
    std::condition_variable cv_;
    std::deque<LogEntry> entries_, pending_;
    uint64_t seq_ = 0;
    size_t lost_ = 0;
    bool writing_ = false;
};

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
    Logger::Get().Add(std::move(e));
}

std::vector<LogEntry> RecentLogs(uint64_t after_seq, size_t max) {
    return Logger::Get().Recent(after_seq, max);
}

}  // namespace turret
