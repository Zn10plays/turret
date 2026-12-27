#pragma once
// Runs whatever cameras are plugged in: none, one, or a stereo pair, changing
// at any time. One worker thread does everything that touches a camera; the
// public calls only record what is wanted, so they never wait for hardware.
//
//   CameraManager cams(config.cameras, config.service.state_dir, state);
//   cams.Start();
//   auto sub = cams.Subscribe("tracker", [](const FrameSet& f) { ... });
//
// Roles: a role with a serial in the config only takes that camera. A role
// without one takes any other camera (right is filled first), and remembers
// it, so the cameras do not swap sides when they are replugged.
//
// A camera that fails is retried with growing pauses and has to deliver images
// on its own before it may join a running one, so it cannot keep interrupting
// the good camera.

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "turret/camera/camera_driver.h"
#include "turret/camera/camera_service.h"
#include "turret/camera/frame_hub.h"
#include "turret/camera/orientation_store.h"
#include "turret/camera/preset_store.h"
#include "turret/camera/stereo_rig.h"
#include "turret/core/config.h"
#include "turret/core/loanable.h"
#include "turret/core/state.h"
#include "turret/stream/snapshot_writer.h"
#include "turret/stream/video_encoder.h"

namespace turret::camera {

struct CameraManagerTiming {   // seconds; tests use shorter ones
    double sync_timeout = 2.0;   // no pairs over the sync cable: free-run
    double stall_timeout = 2.0;  // no images: the camera has failed
    double backoff_min = 2.0;    // pause after a failure, doubling up to max
    double backoff_max = 60.0;
    double healthy = 10.0;       // running this long forgets earlier failures
};

class CameraManager : public CameraService, public VideoFeed, public Loanable {
public:
    // driver: nullptr = the one named in the config.
    CameraManager(CamerasConfig config, const std::string& state_dir, StateStore& state,
                  std::unique_ptr<CameraDriver> driver = nullptr, CameraManagerTiming timing = {});
    ~CameraManager() override;
    CameraManager(const CameraManager&) = delete;
    CameraManager& operator=(const CameraManager&) = delete;

    // What to tell the browser about each picture; before Start().
    void SetVideoNote(stream::VideoEncoder::Note note) { encoder_.SetNote(std::move(note)); }

    void Start();
    // Closes the cameras. Cannot be started again.
    void Stop();

    // CameraService
    void SetStreaming(bool on) override;
    bool ApplySettings(const std::string& camera, const CameraSettings& s, std::string* error) override;
    bool ApplyPreset(const std::string& name, std::string* error) override;
    bool SavePreset(const std::string& name, std::string* error) override;
    bool DeletePreset(const std::string& name, std::string* error) override;
    bool RequestSnapshot(std::string* message) override;
    void NudgeRoi(int dx, int dy) override;

    // VideoFeed
    void AddViewer(const std::string& camera) override { encoder_.AddViewer(camera); }
    void RemoveViewer(const std::string& camera) override { encoder_.RemoveViewer(camera); }
    bool WaitNext(const std::string& camera, uint64_t after_seq, int timeout_ms, Jpeg* out) override {
        return encoder_.WaitNext(camera, after_seq, timeout_ms, out);
    }

    // Loanable
    std::string loan_name() const override { return "cameras"; }
    bool Release(const std::string& borrower, std::string* why) override;
    void Reclaim() override;

    // Frames for processing; see frame_hub.h. Works before Start() and across
    // every camera change.
    std::unique_ptr<Subscription> Subscribe(std::string name, FrameSetCallback callback, double max_fps = 0,
                                            FrameTopic topic = FrameTopic::Sets) {
        return hub_.Subscribe(topic, std::move(name), std::move(callback), max_fps);
    }

private:
    using Clock = std::chrono::steady_clock;

    // What the outside asked for; copied by the worker on every round.
    struct Wanted {
        bool streaming = false;
        bool retry_now = false;     // switched on by hand: forget back-off
        std::string loan;           // borrower
        std::string preset;
        RoleSettings role[2];
        OrientationStore::Flags upside_down{};
    };

    // Turns a growing counter into a rate over about a second.
    class RateMeter {
    public:
        double Update(uint64_t count, Clock::time_point now);
        void Reset() { samples_.clear(); }
    private:
        std::deque<std::pair<Clock::time_point, uint64_t>> samples_;
    };

    // One role. Worker thread only, except the atomics (grab thread).
    struct Slot {
        std::shared_ptr<Camera> cam;      // open, or nullptr
        bool trial = false;               // streaming alone to prove itself
        std::string last_serial;          // remembered while unplugged
        std::string error;
        int failures = 0;
        Clock::time_point next_retry{}, opened{}, started{};
        CameraInfo info;
        CameraLimits limits;
        CameraReadings readings;
        RoleSettings applied;
        bool upside_down = false;         // applied
        RateMeter meter;
        uint64_t unpaired = 0;            // dropped by finished stereo runs

        std::atomic<uint64_t> frames{0}, lost{0};
        std::atomic<bool> delivering{false};       // an image since the last start
        std::atomic<Clock::rep> last_frame{0};
        uint64_t last_number = 0;         // grab thread while streaming
    };

    void Worker();
    void Step(const Wanted& w);
    bool HandleLoan(const Wanted& w);
    void CheckHealth(const Wanted& w);
    void CheckSync();
    void Poll(const Wanted& w);
    void BringUp(int i, const std::string& serial, const Wanted& w);
    void RunEngine(const Wanted& w);
    bool StartEngine(const Wanted& w, int mask);
    void StopEngine();
    void ApplyLive(const Wanted& w);
    void FailSlot(int i, const std::string& error);
    void Unplugged(int i);
    void Drop(int i);
    void BeginRun(int i);
    void CountFrame(int i, const Frame& f);
    void OnMonoFrame(int i, const Frame& f);
    Clock::duration StallTimeout(int i) const;
    Clock::duration Backoff(int failures) const;
    CameraLimits LimitsFor(int i, int mask) const;
    CameraConfig ConfigFor(int i, const Wanted& w, const CameraLimits& limits) const;
    void ExpireSnapshots();
    void Publish(const Wanted& w, bool force);
    VisionStatus BlankStatus(const std::string& loan) const;

    void Wake();                                   // m_ held
    bool Usable(std::string* error) const;         // m_ held
    void OnSnapshotFrame(const FrameSet& set);

    const CamerasConfig cfg_;
    const CameraManagerTiming timing_;
    StateStore& state_;
    std::unique_ptr<CameraDriver> driver_;
    std::string unavailable_;
    PresetStore presets_;
    const OrientationStore orientation_;
    std::mutex orientation_mutex_;                 // one change at a time; taken before m_

    mutable std::mutex m_;                         // the block below
    std::condition_variable cv_, loan_cv_;
    Wanted wanted_;
    VisionStatus status_;                          // last published
    bool dirty_ = false, stopping_ = false, running_ = false;
    bool released_ = false;                        // everything closed for the borrower

    std::mutex snapshot_mutex_;                    // taken after m_, never before
    int snapshots_pending_ = 0;
    Clock::time_point snapshot_deadline_{};

    // Worker thread only.
    std::array<Slot, 2> slots_;                    // left, right
    std::unique_ptr<StereoRig> rig_;
    int engine_mask_ = 0;                          // streaming slots, bit 0 = left
    Clock::time_point engine_started_{}, last_pair_{};
    uint64_t last_pairs_ = 0, pairs_total_ = 0;
    bool paired_ = false;                          // pairs are arriving
    bool cable_bad_ = false;                       // auto sync gave up on the cable
    RateMeter pair_meter_;
    Clock::time_point next_poll_{}, next_publish_{}, next_readings_{};
    std::string last_devices_;

    FrameHub hub_;
    stream::SnapshotWriter snapshots_;
    stream::VideoEncoder encoder_;
    std::unique_ptr<Subscription> view_subs_[2];   // declared after what they use
    std::unique_ptr<Subscription> snapshot_sub_;
    std::thread worker_;
};

}  // namespace turret::camera
