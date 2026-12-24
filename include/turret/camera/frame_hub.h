#pragma once
// Hands camera frames to any number of processors (browser view, snapshots, a
// tracker). Every subscriber runs on its own thread and only ever sees the
// newest frame: a slow one skips frames, and never holds up the camera or the
// others. It ties up at most two driver buffers per camera (the frame being
// worked on and the one waiting).

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "turret/camera/camera.h"

namespace turret::camera {

// One camera's frame, or a synchronised pair in stereo. A side without an
// image has valid() == false.
struct FrameSet {
    Frame left, right;
    uint64_t pair_number = 0;  // pairs only
    double skew_ms = 0;        // pairs only

    bool is_pair() const { return left.valid() && right.valid(); }
};

enum class FrameTopic {
    Sets,   // mono: every frame; stereo: complete pairs only
    Left,   // every frame of one camera, paired or not
    Right,
};

// Runs on the subscriber's own thread. Frames point into driver buffers: do
// not keep copies after returning, clone the pixels instead.
using FrameSetCallback = std::function<void(const FrameSet&)>;

// Destroying it unsubscribes, after waiting for a running callback.
class Subscription {
public:
    ~Subscription();
    Subscription(const Subscription&) = delete;
    Subscription& operator=(const Subscription&) = delete;

    void SetEnabled(bool enabled);  // disabled costs nothing per frame
    uint64_t delivered() const;
    uint64_t skipped() const;       // replaced by a newer frame before use

private:
    friend class FrameHub;
    struct Impl;
    explicit Subscription(std::shared_ptr<Impl> impl);
    std::shared_ptr<Impl> impl_;
};

class FrameHub {
public:
    // max_fps <= 0: every frame the callback can keep up with. May be called
    // at any time, from any thread; subscriptions may outlive the hub.
    std::unique_ptr<Subscription> Subscribe(FrameTopic topic, std::string name, FrameSetCallback callback,
                                            double max_fps = 0, bool enabled = true);
    void Publish(FrameTopic topic, const FrameSet& set);
    // Drop everything waiting, so the camera can be closed.
    void Clear();

private:
    std::mutex mutex_;
    std::vector<std::weak_ptr<Subscription::Impl>> subs_;
};

}  // namespace turret::camera
