#include "turret/camera/frame_hub.h"

#include <algorithm>
#include <condition_variable>
#include <optional>
#include <thread>

#include "turret/core/log.h"

namespace turret::camera {

using Clock = std::chrono::steady_clock;

struct Subscription::Impl {
    FrameTopic topic = FrameTopic::Sets;
    std::string name;
    FrameSetCallback callback;
    Clock::duration interval{0};

    std::mutex mutex;
    std::condition_variable cv;
    bool enabled = true, stopping = false;
    std::optional<FrameSet> waiting;
    Clock::time_point next_due{};
    uint64_t delivered = 0, skipped = 0;
    std::thread thread;

    void Offer(const FrameSet& set) {
        std::optional<FrameSet> old;  // released after the lock
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (!enabled || stopping) return;
            if (interval.count() > 0) {
                const auto now = Clock::now();
                if (now < next_due) return;
                // Keep the average rate, but no burst after a pause.
                next_due = std::max(next_due + interval, now - interval / 2);
            }
            old.swap(waiting);
            if (old) ++skipped;
            waiting = set;
        }
        cv.notify_one();
    }

    void Drop() {
        std::optional<FrameSet> old;
        std::lock_guard<std::mutex> lock(mutex);
        old.swap(waiting);
    }

    // Holds its own reference, so it may outlive the Subscription.
    static void Run(std::shared_ptr<Impl> self) {
        Clock::time_point last_log{};
        while (true) {
            std::optional<FrameSet> current;
            {
                std::unique_lock<std::mutex> lock(self->mutex);
                self->cv.wait(lock, [&] { return self->stopping || self->waiting; });
                if (self->stopping) return;
                current.swap(self->waiting);
                ++self->delivered;
            }
            try {
                self->callback(*current);
            } catch (const std::exception& e) {
                if (Clock::now() - last_log > std::chrono::seconds(5)) {
                    last_log = Clock::now();
                    LOG_ERROR("camera") << "frame subscriber " << self->name << ": " << e.what();
                }
            }
        }
    }
};

Subscription::Subscription(std::shared_ptr<Impl> impl) : impl_(std::move(impl)) {}

Subscription::~Subscription() {
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->stopping = true;
        impl_->waiting.reset();
    }
    impl_->cv.notify_all();
    if (impl_->thread.get_id() == std::this_thread::get_id()) impl_->thread.detach();
    else impl_->thread.join();
}

void Subscription::SetEnabled(bool enabled) {
    std::optional<FrameSet> old;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->enabled = enabled;
    if (!enabled) old.swap(impl_->waiting);
}

uint64_t Subscription::delivered() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->delivered;
}

uint64_t Subscription::skipped() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->skipped;
}

std::unique_ptr<Subscription> FrameHub::Subscribe(FrameTopic topic, std::string name, FrameSetCallback callback,
                                                  double max_fps, bool enabled) {
    auto impl = std::make_shared<Subscription::Impl>();
    impl->topic = topic;
    impl->name = std::move(name);
    impl->callback = std::move(callback);
    impl->enabled = enabled;
    if (max_fps > 0) {
        impl->interval = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / max_fps));
    }
    impl->thread = std::thread(&Subscription::Impl::Run, impl);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        subs_.push_back(impl);
    }
    return std::unique_ptr<Subscription>(new Subscription(std::move(impl)));
}

void FrameHub::Publish(FrameTopic topic, const FrameSet& set) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (size_t i = 0; i < subs_.size();) {
        const auto sub = subs_[i].lock();
        if (!sub) { subs_.erase(subs_.begin() + static_cast<long>(i)); continue; }
        if (sub->topic == topic) sub->Offer(set);
        ++i;
    }
}

void FrameHub::Clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& weak : subs_) if (const auto sub = weak.lock()) sub->Drop();
}

}  // namespace turret::camera
