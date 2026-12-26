#pragma once
// Control from the browser. One client at a time holds control; the server
// identifies clients by an opaque id. Thread-safe.
//
//   Acquire  take control if it is free (or already ours, or `force`)
//   Jog      stick values -1..1; ignored unless the client holds control.
//            Must be repeated: input older than `jog_timeout` reads as zero.
//   Aim      mouse movement as angles in rev; adds up until the next Read()
//   Trigger  0..1, must be repeated like Jog
//   KeepAlive  the client is alive but not jogging
//   Release / ClientGone   give control up
//
// connected() (via Read) is true while the holder has been heard from within
// `client_timeout`; after that the holder also loses control.

#include <cstdint>
#include <mutex>

#include "turret/input/control_source.h"
#include "turret/input/teleop.h"

namespace turret {

class WebSource : public ControlSource {
public:
    explicit WebSource(const TeleopConfig& teleop,
                       std::chrono::milliseconds jog_timeout = std::chrono::milliseconds(300),
                       std::chrono::milliseconds client_timeout = std::chrono::milliseconds(2000))
        : teleop_(teleop), jog_timeout_(jog_timeout), client_timeout_(client_timeout) {}

    bool Acquire(uint64_t client, bool force = false);
    bool Jog(uint64_t client, double yaw, double pitch, bool fine);
    bool Aim(uint64_t client, double dyaw, double dpitch);
    bool Trigger(uint64_t client, double value);
    void KeepAlive(uint64_t client);
    void Release(uint64_t client);
    void ClientGone(uint64_t client) { Release(client); }
    uint64_t holder() const;  // 0 = nobody

    SourceId id() const override { return SourceId::Web; }
    SourceInput Read(Clock::time_point now) override;

private:
    void ExpireLocked(Clock::time_point now) const;
    void ClearLocked();

    TeleopConfig teleop_;
    std::chrono::milliseconds jog_timeout_, client_timeout_;
    mutable std::mutex m_;
    mutable uint64_t holder_ = 0;
    Clock::time_point last_seen_{}, last_jog_{}, last_trigger_{}, last_aim_{};
    double yaw_ = 0, pitch_ = 0;
    double aim_yaw_ = 0, aim_pitch_ = 0;   // not handed over yet
    double trigger_ = 0;
    bool fine_ = false;
};

}  // namespace turret
