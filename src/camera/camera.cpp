#include "turret/camera/camera.h"

#include <algorithm>

namespace turret::camera {

struct FrameLedger::Token {
    Token(std::shared_ptr<State> s, std::shared_ptr<const void> o)
        : state(std::move(s)), owner(std::move(o)) {
        std::lock_guard<std::mutex> lock(state->mutex);
        ++state->count;
    }
    ~Token() {
        owner.reset();  // the buffer must be back before the count says so
        std::lock_guard<std::mutex> lock(state->mutex);
        if (--state->count == 0) state->cv.notify_all();
    }
    std::shared_ptr<State> state;
    std::shared_ptr<const void> owner;
};

std::shared_ptr<const void> FrameLedger::Track(std::shared_ptr<const void> owner) {
    return std::make_shared<Token>(state_, std::move(owner));
}

bool FrameLedger::WaitAllReleased(std::chrono::milliseconds timeout) const {
    std::unique_lock<std::mutex> lock(state_->mutex);
    return state_->cv.wait_for(lock, timeout, [&] { return state_->count == 0; });
}

int FrameLedger::outstanding() const {
    std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->count;
}

namespace {

// Nearest min + k * inc that is <= max.
int Snap(int value, int min, int max, int inc) {
    inc = std::max(inc, 1);
    value = std::clamp(value, min, std::max(min, max));
    const int down = min + (value - min) / inc * inc;
    const int up = down + inc;
    return (up <= max && up - value < value - down) ? up : down;
}

}  // namespace

Roi FitRoi(const Roi& wanted, const CameraLimits& l) {
    if (l.width_max <= 0 || l.height_max <= 0) return wanted;
    Roi r;
    r.width = Snap(wanted.width > 0 ? wanted.width : l.width_max, l.width_min, l.width_max, l.width_inc);
    r.height = Snap(wanted.height > 0 ? wanted.height : l.height_max, l.height_min, l.height_max, l.height_inc);
    const int free_x = l.width_max - r.width, free_y = l.height_max - r.height;
    r.offset_x = Snap(wanted.offset_x >= 0 ? wanted.offset_x : free_x / 2, 0, free_x, l.offset_x_inc);
    r.offset_y = Snap(wanted.offset_y >= 0 ? wanted.offset_y : free_y / 2, 0, free_y, l.offset_y_inc);
    return r;
}

bool Camera::SetRoi(const Roi& roi) {
    const bool was_grabbing = IsGrabbing();
    FrameCallback cb = callback_;
    if (was_grabbing) Stop();

    CameraConfig c = config();
    c.roi = roi;
    bool ok = Configure(c);
    if (was_grabbing) ok = Start(std::move(cb)) && ok;
    return ok;
}

const char* ToString(TriggerMode mode) {
    switch (mode) {
        case TriggerMode::FreeRun: return "free-run";
        case TriggerMode::Software: return "software";
        case TriggerMode::Hardware: return "hardware";
    }
    return "?";
}

}  // namespace turret::camera
