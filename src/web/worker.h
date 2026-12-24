#pragma once
// A small thread with a bounded job queue, for calls that may block. Optionally
// also runs `periodic` every `period`.

#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace turret::web {

class Worker {
public:
    using Clock = std::chrono::steady_clock;

    explicit Worker(int threads, size_t max_jobs, std::chrono::milliseconds period = {},
                    std::function<void()> periodic = {})
        : max_jobs_(max_jobs), period_(period), periodic_(std::move(periodic)) {
        for (int i = 0; i < threads; ++i) threads_.emplace_back([this] { Run(); });
    }
    ~Worker() { RequestStop(); for (auto& t : threads_) t.join(); }

    // False if the queue is full.
    bool Post(std::function<void()> job) {
        {
            std::lock_guard<std::mutex> l(m_);
            if (stopping_ || jobs_.size() >= max_jobs_) return false;
            jobs_.push_back(std::move(job));
        }
        cv_.notify_one();
        return true;
    }
    // Drops the queued jobs; the destructor waits for the running one.
    void RequestStop() {
        { std::lock_guard<std::mutex> l(m_); stopping_ = true; jobs_.clear(); }
        cv_.notify_all();
    }

private:
    void Run() {
        auto next = Clock::now();
        std::unique_lock<std::mutex> l(m_);
        while (!stopping_) {
            std::function<void()> job;
            if (!jobs_.empty()) {
                job = std::move(jobs_.front());
                jobs_.pop_front();
            } else if (periodic_ && Clock::now() >= next) {
                job = periodic_;
                next = std::max(next + period_, Clock::now());
            } else {
                if (periodic_) cv_.wait_until(l, next); else cv_.wait(l);
                continue;
            }
            l.unlock();
            try { job(); } catch (...) {}  // jobs report their own errors
            job = nullptr;
            l.lock();
        }
    }

    const size_t max_jobs_;
    const std::chrono::milliseconds period_;
    const std::function<void()> periodic_;
    std::mutex m_;
    std::condition_variable cv_;
    std::deque<std::function<void()>> jobs_;
    bool stopping_ = false;
    std::vector<std::thread> threads_;
};

}  // namespace turret::web
