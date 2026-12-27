#include "turret/camera/camera_manager.h"

#include <algorithm>
#include <filesystem>

#include "turret/camera/upright_camera.h"
#include "turret/core/log.h"

namespace turret::camera {
namespace {

constexpr auto kTick = std::chrono::milliseconds(50);
constexpr auto kPublishEvery = std::chrono::milliseconds(200);
constexpr int kMaxPendingSnapshots = 3;
const char* const kNames[2] = {"left", "right"};
const char* const kCableHint = "no images: is the sync cable connected?";

std::chrono::steady_clock::duration Seconds(double s) {
    return std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(s));
}

bool Same(const RoleSettings& a, const RoleSettings& b) {
    return a.width == b.width && a.height == b.height && a.offset_x == b.offset_x && a.offset_y == b.offset_y &&
           a.exposure_us == b.exposure_us && a.gain_db == b.gain_db && a.frame_rate_hz == b.frame_rate_hz &&
           a.auto_exposure == b.auto_exposure;
}

Roi WantedRoi(const RoleSettings& r) { return {r.width, r.height, r.offset_x, r.offset_y}; }

}  // namespace

double CameraManager::RateMeter::Update(uint64_t count, Clock::time_point now) {
    samples_.emplace_back(now, count);
    while (samples_.size() > 2 && now - samples_[1].first >= std::chrono::seconds(1)) samples_.pop_front();
    const double s = std::chrono::duration<double>(now - samples_.front().first).count();
    return s > 0.1 ? static_cast<double>(count - samples_.front().second) / s : 0.0;
}

// ---------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------

CameraManager::CameraManager(CamerasConfig config, const std::string& state_dir, StateStore& state,
                             std::unique_ptr<CameraDriver> driver, CameraManagerTiming timing)
    : cfg_(std::move(config)), timing_(timing), state_(state),
      driver_(driver ? std::move(driver) : MakeCameraDriver(cfg_)),
      presets_(cfg_.presets, state_dir), orientation_(state_dir),
      snapshots_(cfg_.snapshot_dir, cfg_.snapshot_min_free_mb),
      encoder_({kNames[0], kNames[1]}, cfg_.view_max_width, cfg_.jpeg_quality,
               [this](size_t i, bool watched) { view_subs_[i]->SetEnabled(watched); }) {
    if (!driver_) unavailable_ = "cameras are disabled in the config";
    else unavailable_ = driver_->unavailable();

    wanted_.streaming = cfg_.autostart;
    wanted_.upside_down = orientation_.Load();
    if (const auto p = presets_.Find(cfg_.default_preset)) {
        wanted_.preset = p->name;
        for (int i = 0; i < 2; ++i) wanted_.role[i] = p->role[i];
    }
    for (int i = 0; i < 2; ++i) {
        view_subs_[i] = hub_.Subscribe(
            i == 0 ? FrameTopic::Left : FrameTopic::Right, std::string("view ") + kNames[i],
            [this, i](const FrameSet& s) { encoder_.Encode(static_cast<size_t>(i), i == 0 ? s.left : s.right); },
            cfg_.view_fps, false);
    }
    snapshot_sub_ = hub_.Subscribe(FrameTopic::Sets, "snapshot",
                                   [this](const FrameSet& s) { OnSnapshotFrame(s); }, 0, false);
    status_ = BlankStatus("");
    state_.SetVision(status_);
}

CameraManager::~CameraManager() { Stop(); }

void CameraManager::Start() {
    std::lock_guard<std::mutex> lock(m_);
    if (running_ || stopping_) return;
    if (!unavailable_.empty()) {
        LOG_WARN("camera") << unavailable_;
        return;
    }
    running_ = true;
    worker_ = std::thread(&CameraManager::Worker, this);
}

void CameraManager::Stop() {
    {
        std::lock_guard<std::mutex> lock(m_);
        stopping_ = true;
    }
    cv_.notify_all();
    loan_cv_.notify_all();
    encoder_.Stop();
    if (worker_.joinable()) worker_.join();
}

// ---------------------------------------------------------------------
// Requests (any thread)
// ---------------------------------------------------------------------

void CameraManager::Wake() {
    dirty_ = true;
    cv_.notify_all();
}

bool CameraManager::Usable(std::string* error) const {
    if (!unavailable_.empty()) *error = unavailable_;
    else if (!wanted_.loan.empty()) *error = "the cameras are lent to " + wanted_.loan;
    else return true;
    return false;
}

void CameraManager::SetStreaming(bool on) {
    std::lock_guard<std::mutex> lock(m_);
    if (on && !wanted_.streaming) wanted_.retry_now = true;
    wanted_.streaming = on;
    Wake();
}

bool CameraManager::ApplySettings(const std::string& camera, const CameraSettings& s, std::string* error) {
    if (!ValidateSettings(s, error)) return false;
    int only = -1;
    if (camera == kNames[0]) only = 0;
    else if (camera == kNames[1]) only = 1;
    else if (!camera.empty()) { *error = "no such camera"; return false; }

    std::unique_lock<std::mutex> turning(orientation_mutex_, std::defer_lock);
    if (s.upside_down) turning.lock();
    std::unique_lock<std::mutex> lock(m_);
    if (!Usable(error)) return false;
    if (only >= 0 && status_.cameras[only].state == CameraState::Absent) {
        *error = std::string("the ") + kNames[only] + " camera is not connected";
        return false;
    }
    for (int i = 0; i < 2; ++i) {
        RoleSettings& r = wanted_.role[i];
        // Stereo needs equal sizes and rates; keeping them equal always means
        // the second camera can join at any time.
        if (s.width) r.width = *s.width;
        if (s.height) r.height = *s.height;
        if (s.frame_rate_hz) r.frame_rate_hz = *s.frame_rate_hz;
        if (only >= 0 && only != i) continue;
        if (s.upside_down && *s.upside_down != wanted_.upside_down[i]) {
            wanted_.upside_down[i] = *s.upside_down;
            // Keep looking at the same part of the sensor.
            const CameraStatus& c = status_.cameras[i];
            if (c.sensor_width > 0 && r.offset_x >= 0) r.offset_x = std::max(c.sensor_width - c.roi.width - r.offset_x, 0);
            if (c.sensor_height > 0 && r.offset_y >= 0) r.offset_y = std::max(c.sensor_height - c.roi.height - r.offset_y, 0);
        }
        if (s.offset_x) r.offset_x = std::max(*s.offset_x, -1);
        if (s.offset_y) r.offset_y = std::max(*s.offset_y, -1);
        if (s.gain_db) r.gain_db = *s.gain_db;
        // Leaving auto exposure without a value keeps the brightness; a value
        // without a word about auto exposure means manual.
        const bool to_manual = r.auto_exposure && !s.auto_exposure.value_or(!s.exposure_us);
        if (to_manual && status_.cameras[i].exposure_us > 0) r.exposure_us = status_.cameras[i].exposure_us;
        if (to_manual) r.auto_exposure = false;
        if (s.auto_exposure) r.auto_exposure = *s.auto_exposure;
        if (s.exposure_us) r.exposure_us = *s.exposure_us;
    }
    if (s.width || s.height || s.offset_x || s.offset_y || s.exposure_us || s.gain_db || s.frame_rate_hz || s.auto_exposure)
        wanted_.preset.clear();
    Wake();
    if (!s.upside_down) return true;
    const auto flags = wanted_.upside_down;
    lock.unlock();   // the disk may be slow
    if (orientation_.Save(flags, error)) return true;
    *error = "changed, but lost at the next start: " + *error;
    return false;
}

bool CameraManager::ApplyPreset(const std::string& name, std::string* error) {
    const auto p = presets_.Find(name);
    if (!p) { *error = "no such preset"; return false; }
    std::lock_guard<std::mutex> lock(m_);
    if (!Usable(error)) return false;
    for (int i = 0; i < 2; ++i) wanted_.role[i] = p->role[i];
    wanted_.preset = p->name;
    Wake();
    return true;
}

bool CameraManager::SavePreset(const std::string& name, std::string* error) {
    NamedPreset p;
    p.name = name;
    {
        std::lock_guard<std::mutex> lock(m_);
        if (!Usable(error)) return false;
        for (int i = 0; i < 2; ++i) {
            p.role[i] = wanted_.role[i];
            // "Leave the gain as is" would not bring back today's picture.
            if (p.role[i].gain_db < 0 && status_.cameras[i].exposure_us > 0) p.role[i].gain_db = status_.cameras[i].gain_db;
        }
    }
    if (!presets_.Save(p, error)) return false;
    std::lock_guard<std::mutex> lock(m_);
    wanted_.preset = name;
    Wake();
    return true;
}

bool CameraManager::DeletePreset(const std::string& name, std::string* error) {
    if (!presets_.Delete(name, error)) return false;
    std::lock_guard<std::mutex> lock(m_);
    if (wanted_.preset == name) wanted_.preset.clear();
    Wake();
    return true;
}

void CameraManager::NudgeRoi(int dx, int dy) {
    dx = std::clamp(dx, -20000, 20000);
    dy = std::clamp(dy, -20000, 20000);
    std::lock_guard<std::mutex> lock(m_);
    std::string ignored;
    if (!Usable(&ignored) || (dx == 0 && dy == 0)) return;
    for (int i = 0; i < 2; ++i) {
        const CameraStatus& c = status_.cameras[i];
        if (c.sensor_width == 0) continue;
        RoleSettings& r = wanted_.role[i];
        // The wanted offset is kept unrounded, so small steps add up.
        if (dx) r.offset_x = std::clamp((r.offset_x >= 0 ? r.offset_x : c.roi.offset_x) + dx, 0, std::max(c.sensor_width - c.roi.width, 0));
        if (dy) r.offset_y = std::clamp((r.offset_y >= 0 ? r.offset_y : c.roi.offset_y) + dy, 0, std::max(c.sensor_height - c.roi.height, 0));
        wanted_.preset.clear();
    }
    Wake();
}

bool CameraManager::RequestSnapshot(std::string* message) {
    {
        std::lock_guard<std::mutex> lock(m_);
        if (!Usable(message)) return false;
        const bool any = std::any_of(status_.cameras.begin(), status_.cameras.end(),
                                     [](const CameraStatus& c) { return c.state == CameraState::Streaming; });
        if (!wanted_.streaming || !any) { *message = "no camera is streaming"; return false; }
    }
    if (!snapshots_.HasSpace(message)) return false;
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    if (snapshots_pending_ >= kMaxPendingSnapshots) {
        *message = "still saving the previous snapshots";
        return false;
    }
    ++snapshots_pending_;
    snapshot_deadline_ = Clock::now() + Seconds(5);
    snapshot_sub_->SetEnabled(true);
    *message = "saving a snapshot";
    return true;
}

void CameraManager::OnSnapshotFrame(const FrameSet& set) {
    {
        std::lock_guard<std::mutex> lock(snapshot_mutex_);
        if (snapshots_pending_ == 0) return;
        if (--snapshots_pending_ == 0) snapshot_sub_->SetEnabled(false);
    }
    std::vector<Frame> frames;
    if (set.left.valid()) frames.push_back(set.left);
    if (set.right.valid()) frames.push_back(set.right);
    std::string error;
    if (!snapshots_.Save(frames, &error)) LOG_WARN("snapshot") << "not saved: " << error;
}

void CameraManager::ExpireSnapshots() {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    if (snapshots_pending_ == 0 || Clock::now() < snapshot_deadline_) return;
    snapshots_pending_ = 0;
    snapshot_sub_->SetEnabled(false);
    LOG_WARN("snapshot") << "not saved: no image arrived";
}

bool CameraManager::Release(const std::string& borrower, std::string* why) {
    std::unique_lock<std::mutex> lock(m_);
    if (!wanted_.loan.empty()) {
        if (why) *why = "already lent to " + wanted_.loan;
        return false;
    }
    wanted_.loan = borrower.empty() ? "another program" : borrower;
    if (!running_ || stopping_) {
        status_ = BlankStatus(wanted_.loan);
        state_.SetVision(status_);
        return true;
    }
    Wake();
    loan_cv_.wait_for(lock, std::chrono::seconds(10), [&] { return released_ || stopping_; });
    if (released_ || stopping_) return true;
    wanted_.loan.clear();
    Wake();
    if (why) *why = "the cameras did not close in time";
    return false;
}

void CameraManager::Reclaim() {
    std::lock_guard<std::mutex> lock(m_);
    if (wanted_.loan.empty()) return;
    wanted_.loan.clear();
    wanted_.retry_now = true;
    if (!running_) {
        status_ = BlankStatus("");
        state_.SetVision(status_);
    }
    Wake();
}

// ---------------------------------------------------------------------
// Worker
// ---------------------------------------------------------------------

void CameraManager::Worker() {
    while (true) {
        Wanted w;
        bool changed;
        {
            std::unique_lock<std::mutex> lock(m_);
            cv_.wait_for(lock, kTick, [&] { return stopping_ || dirty_; });
            if (stopping_) break;
            // Only the newest request counts: a dragged ROI sends many.
            changed = dirty_;
            dirty_ = false;
            w = wanted_;
            wanted_.retry_now = false;
        }
        try {
            Step(w);
        } catch (const std::exception& e) {
            LOG_ERROR("camera") << "worker: " << e.what();
        }
        Publish(w, changed);
    }
    StopEngine();
    for (int i = 0; i < 2; ++i) Drop(i);
    driver_->Suspend();
}

void CameraManager::Step(const Wanted& w) {
    if (w.retry_now) {
        for (auto& s : slots_) { s.next_retry = {}; s.failures = 0; }
        next_poll_ = {};
        cable_bad_ = false;
    }
    if (HandleLoan(w)) return;
    CheckHealth(w);
    const bool empty = !slots_[0].cam || !slots_[1].cam;
    if (empty && Clock::now() >= next_poll_) {
        Poll(w);
        next_poll_ = Clock::now() + Seconds(cfg_.hotplug_poll_s);
    }
    RunEngine(w);
    ExpireSnapshots();
}

// True while the cameras belong to somebody else.
bool CameraManager::HandleLoan(const Wanted& w) {
    bool released;
    {
        std::lock_guard<std::mutex> lock(m_);
        released = released_;
    }
    if (w.loan.empty()) {
        if (released) {
            LOG_INFO("camera") << "cameras are back";
            std::lock_guard<std::mutex> lock(m_);
            released_ = false;
        }
        return false;
    }
    if (released) return true;
    StopEngine();
    for (int i = 0; i < 2; ++i) {
        Drop(i);
        slots_[i].error.clear();
    }
    driver_->Suspend();
    LOG_INFO("camera") << "cameras lent to " << w.loan;
    {
        std::lock_guard<std::mutex> lock(m_);
        released_ = true;
    }
    loan_cv_.notify_all();
    return true;
}

CameraManager::Clock::duration CameraManager::Backoff(int failures) const {
    if (failures <= 0) return Clock::duration::zero();
    return Seconds(std::min(timing_.backoff_max, timing_.backoff_min * double(1 << std::min(failures - 1, 16))));
}

CameraManager::Clock::duration CameraManager::StallTimeout(int i) const {
    const Slot& s = slots_[i];
    double rate = s.readings.max_fps;
    if (s.applied.frame_rate_hz > 0) rate = rate > 0 ? std::min(rate, s.applied.frame_rate_hz) : s.applied.frame_rate_hz;
    // Slow on purpose (long exposure, low rate) is not a failure.
    return Seconds(std::max(timing_.stall_timeout, rate > 0 ? 4.0 / rate : 0.0));
}

void CameraManager::Drop(int i) {
    Slot& s = slots_[i];
    if (!s.cam) return;
    if (engine_mask_ & (1 << i)) StopEngine();
    s.trial = false;
    s.cam->Close();
    s.cam.reset();
    s.readings = {};
    s.meter.Reset();
}

void CameraManager::FailSlot(int i, const std::string& error) {
    Slot& s = slots_[i];
    if (s.cam && s.cam->IsRemoved()) { Unplugged(i); return; }
    Drop(i);
    s.error = error.empty() ? "camera error" : error;
    const auto pause = Backoff(++s.failures);
    s.next_retry = Clock::now() + pause;
    LOG_WARN("camera") << kNames[i] << ": " << s.error << "; next try in "
                       << std::chrono::duration<double>(pause).count() << " s";
}

void CameraManager::Unplugged(int i) {
    Slot& s = slots_[i];
    LOG_WARN("camera") << kNames[i] << " camera disconnected (s/n " << s.last_serial << ")";
    // Gone again right after it came: a loose plug counts as a failure.
    s.failures = Clock::now() - s.opened < Seconds(timing_.healthy) ? s.failures + 1 : 0;
    s.next_retry = Clock::now() + Backoff(s.failures);
    Drop(i);
    s.error.clear();
    cable_bad_ = false;  // the cable may be fitted when it comes back
}

void CameraManager::CheckHealth(const Wanted& w) {
    for (int i = 0; i < 2; ++i) {
        Slot& s = slots_[i];
        if (!s.cam) continue;
        if (s.cam->IsRemoved()) { Unplugged(i); continue; }
        const auto now = Clock::now();
        const bool streaming = engine_mask_ & (1 << i);
        if (!s.trial && !streaming) continue;

        const auto last = std::max(s.started, Clock::time_point(Clock::duration(s.last_frame.load())));
        // The slave of a sync cable depends on it; CheckSync() looks after that.
        const bool slave = rig_ && i == 1 && rig_->config().sync == StereoSync::MasterSlave;
        if (s.trial && (s.delivering || !w.streaming)) {
            s.cam->Stop();
            s.trial = false;
            s.error.clear();
        } else if (!s.cam->IsGrabbing()) {
            const std::string e = s.cam->last_error();
            FailSlot(i, e.empty() ? "stopped unexpectedly" : e);
        } else if (!slave && now - last > StallTimeout(i)) {
            FailSlot(i, "connected, but sends no images");
        } else if (streaming && s.delivering && now - s.opened > Seconds(timing_.healthy)) {
            s.failures = 0;
        }
    }
    CheckSync();
}

void CameraManager::CheckSync() {
    if (!rig_) return;
    const auto now = Clock::now();
    const uint64_t pairs = rig_->stats().pairs;
    if (pairs != last_pairs_) {
        pairs_total_ += pairs - last_pairs_;
        last_pairs_ = pairs;
        last_pair_ = now;
        paired_ = true;
        if (slots_[1].error == kCableHint) slots_[1].error.clear();
        return;
    }
    if (now - std::max(engine_started_, last_pair_) <= std::max(Seconds(timing_.sync_timeout), StallTimeout(0))) return;
    paired_ = false;
    if (rig_->config().sync != StereoSync::MasterSlave || !slots_[0].delivering) return;
    if (cfg_.sync == "auto") {
        LOG_WARN("camera") << "no pairs over the sync cable: the cameras now run unsynchronised";
        cable_bad_ = true;
        StopEngine();
    } else if (slots_[1].error.empty()) {
        slots_[1].error = kCableHint;
        LOG_WARN("camera") << "right: " << kCableHint;
    }
}

// Look for cameras for the empty roles.
void CameraManager::Poll(const Wanted& w) {
    const auto devices = driver_->Enumerate();
    std::string list;
    for (const auto& d : devices) list += (list.empty() ? "" : ", ") + d.model + " s/n " + d.serial;
    if (list != last_devices_) {
        LOG_INFO("camera") << "connected: " << (list.empty() ? "none" : list);
        last_devices_ = list;
    }

    const std::string* configured[2] = {&cfg_.left_serial, &cfg_.right_serial};
    std::string found[2];
    auto usable = [&](const std::string& serial, int role) {
        const int other = 1 - role;
        return !(slots_[other].cam && slots_[other].last_serial == serial) && found[other] != serial &&
               *configured[other] != serial;
    };
    auto connected = [&](const std::string& serial) {
        return std::any_of(devices.begin(), devices.end(), [&](const CameraInfo& d) { return d.serial == serial; });
    };
    // First the cameras that belong somewhere, then anything left over.
    for (int i : {1, 0}) {
        const std::string& own = configured[i]->empty() ? slots_[i].last_serial : *configured[i];
        if (!slots_[i].cam && !own.empty() && connected(own) && usable(own, i)) found[i] = own;
    }
    for (int i : {1, 0}) {
        if (slots_[i].cam || !found[i].empty() || !configured[i]->empty()) continue;
        for (const auto& d : devices) {
            if (usable(d.serial, i)) { found[i] = d.serial; break; }
        }
    }
    for (int i : {1, 0}) {
        Slot& s = slots_[i];
        if (s.cam) continue;
        if (found[i].empty()) s.error.clear();  // simply not there
        else if (Clock::now() >= s.next_retry) BringUp(i, found[i], w);
    }
}

void CameraManager::BringUp(int i, const std::string& serial, const Wanted& w) {
    Slot& s = slots_[i];
    s.last_serial = serial;
    CameraConfig c = ConfigFor(i, w, {});
    std::shared_ptr<Camera> cam = std::make_shared<UprightCamera>(driver_->Create(c));
    if (!cam->Open() || !cam->Configure(c)) {
        const std::string error = cam->last_error();
        cam->Close();
        FailSlot(i, error);
        return;
    }
    s.cam = std::move(cam);
    s.opened = Clock::now();
    s.info = s.cam->info();
    s.limits = s.cam->limits();
    s.readings = s.cam->Readings();
    s.applied = w.role[i];
    s.upside_down = w.upside_down[i];
    if (!(w.streaming && engine_mask_)) {
        s.error.clear();
        return;
    }
    // Another camera is running. Joining means restarting that one, so first
    // make sure this one really delivers.
    BeginRun(i);
    if (s.cam->Start([this, i](const Frame& f) { CountFrame(i, f); })) s.trial = true;
    else FailSlot(i, s.cam->last_error());
}

CameraLimits CameraManager::LimitsFor(int i, int mask) const {
    CameraLimits l = slots_[i].limits;
    if (mask == 3) {  // the same size must fit both
        const CameraLimits& o = slots_[1 - i].limits;
        l.width_max = std::min(l.width_max, o.width_max);
        l.height_max = std::min(l.height_max, o.height_max);
        l.width_min = std::max(l.width_min, o.width_min);
        l.height_min = std::max(l.height_min, o.height_min);
        l.width_inc = std::max(l.width_inc, o.width_inc);
        l.height_inc = std::max(l.height_inc, o.height_inc);
    }
    return l;
}

CameraConfig CameraManager::ConfigFor(int i, const Wanted& w, const CameraLimits& limits) const {
    const RoleSettings& r = w.role[i];
    CameraConfig c;
    c.serial = slots_[i].last_serial;
    c.name = kNames[i];
    c.pixel_format = cfg_.pixel_format;
    c.roi = FitRoi(WantedRoi(r), limits);
    c.exposure_us = r.exposure_us;
    c.gain_db = r.gain_db;
    c.auto_exposure = r.auto_exposure;
    c.frame_rate_hz = r.frame_rate_hz;
    c.upside_down = w.upside_down[i];
    return c;
}

// Make what is streaming match what is wanted and available.
void CameraManager::RunEngine(const Wanted& w) {
    for (int attempt = 0; attempt < 3; ++attempt) {  // a failed start leaves fewer cameras
        int ready = 0;
        for (int i = 0; i < 2; ++i) if (slots_[i].cam && !slots_[i].trial) ready |= 1 << i;
        const int mask = w.streaming ? ready : 0;

        bool restart = mask != engine_mask_;
        for (int i = 0; i < 2 && !restart; ++i) {
            if (!(mask & (1 << i))) continue;
            const RoleSettings &a = slots_[i].applied, &b = w.role[i];
            const CameraLimits l = LimitsFor(i, mask);
            const Roi ra = FitRoi(WantedRoi(a), l), rb = FitRoi(WantedRoi(b), l);
            restart = ra.width != rb.width || ra.height != rb.height || a.frame_rate_hz != b.frame_rate_hz ||
                      a.auto_exposure != b.auto_exposure || slots_[i].upside_down != w.upside_down[i];
        }
        if (engine_mask_ && restart) StopEngine();
        if (mask && !engine_mask_) {
            if (StartEngine(w, mask)) return;
            continue;
        }
        if (engine_mask_) { ApplyLive(w); return; }

        // Idle: keep the cameras set up, so the status shows real values.
        for (int i = 0; i < 2; ++i) {
            Slot& s = slots_[i];
            if (!(ready & (1 << i)) || (Same(s.applied, w.role[i]) && s.upside_down == w.upside_down[i])) continue;
            s.applied = w.role[i];
            s.upside_down = w.upside_down[i];
            if (!s.cam->Configure(ConfigFor(i, w, LimitsFor(i, ready)))) FailSlot(i, s.cam->last_error());
            else s.readings = s.cam->Readings();
        }
        return;
    }
}

void CameraManager::BeginRun(int i) {
    Slot& s = slots_[i];
    s.delivering = false;
    s.started = Clock::now();
    s.meter.Reset();
}

void CameraManager::CountFrame(int i, const Frame& f) {
    Slot& s = slots_[i];
    // Numbers that go back mean the camera started counting again.
    if (s.delivering && f.frame_number > s.last_number + 1) s.lost += f.frame_number - s.last_number - 1;
    s.last_number = f.frame_number;
    s.last_frame = f.host_time.time_since_epoch().count();
    ++s.frames;
    s.delivering = true;
}

void CameraManager::OnMonoFrame(int i, const Frame& f) {
    CountFrame(i, f);
    FrameSet set;
    (i == 0 ? set.left : set.right) = f;
    hub_.Publish(i == 0 ? FrameTopic::Left : FrameTopic::Right, set);
    hub_.Publish(FrameTopic::Sets, set);
}

bool CameraManager::StartEngine(const Wanted& w, int mask) {
    for (int i = 0; i < 2; ++i) {
        if (!(mask & (1 << i))) continue;
        BeginRun(i);
        slots_[i].applied = w.role[i];
        slots_[i].upside_down = w.upside_down[i];
    }
    if (mask == 3) {
        StereoConfig c;
        c.left = ConfigFor(0, w, LimitsFor(0, mask));
        c.right = ConfigFor(1, w, LimitsFor(1, mask));
        c.software_trigger_hz = w.role[0].frame_rate_hz;
        if (cfg_.sync == "software") c.sync = StereoSync::Software;
        else if (cfg_.sync == "free" || (cfg_.sync == "auto" && cable_bad_)) c.sync = StereoSync::FreeRun;
        else c.sync = StereoSync::MasterSlave;

        rig_ = std::make_unique<StereoRig>(slots_[0].cam, slots_[1].cam, c);
        const bool ok = rig_->Open() && rig_->Start(
            [this](const StereoFrame& p) { hub_.Publish(FrameTopic::Sets, {p.left, p.right, p.pair_number, p.skew_ms}); },
            [this](bool is_left, const Frame& f) {
                CountFrame(is_left ? 0 : 1, f);
                FrameSet set;
                (is_left ? set.left : set.right) = f;
                hub_.Publish(is_left ? FrameTopic::Left : FrameTopic::Right, set);
            });
        if (!ok) {
            const int bad = rig_->failed_camera() == slots_[0].cam.get() ? 0 : 1;
            rig_.reset();
            hub_.Clear();
            FailSlot(bad, slots_[bad].cam->last_error());
            return false;
        }
    } else {
        const int i = mask == 1 ? 0 : 1;
        Camera& cam = *slots_[i].cam;
        if (!cam.Configure(ConfigFor(i, w, LimitsFor(i, mask))) ||
            !cam.Start([this, i](const Frame& f) { OnMonoFrame(i, f); })) {
            FailSlot(i, cam.last_error());
            return false;
        }
    }
    engine_mask_ = mask;
    engine_started_ = Clock::now();
    last_pairs_ = 0;
    paired_ = false;
    pair_meter_.Reset();
    for (int i = 0; i < 2; ++i) {
        if (mask & (1 << i)) slots_[i].readings = slots_[i].cam->Readings();
    }
    LOG_INFO("camera") << "streaming: " << (mask == 3 ? "stereo" : kNames[mask == 1 ? 0 : 1]);
    return true;
}

void CameraManager::StopEngine() {
    if (!engine_mask_) return;
    if (rig_) {
        rig_->Stop();
        const StereoStats st = rig_->stats();
        if (st.pairs > 0) {  // without any pair it was only a try of the cable
            slots_[0].unpaired += st.dropped_left;
            slots_[1].unpaired += st.dropped_right;
        }
        rig_.reset();
        if (slots_[1].error == kCableHint) slots_[1].error.clear();
    } else {
        slots_[engine_mask_ == 1 ? 0 : 1].cam->Stop();
    }
    engine_mask_ = 0;
    // No image may still be waiting anywhere when a camera gets closed.
    hub_.Clear();
    encoder_.Clear();
}

// Changes that need no restart.
void CameraManager::ApplyLive(const Wanted& w) {
    bool changed = false;
    for (int i = 0; i < 2; ++i) {
        Slot& s = slots_[i];
        const RoleSettings& r = w.role[i];
        if (!(engine_mask_ & (1 << i)) || Same(s.applied, r)) continue;
        const Roi before = s.cam->config().roi;
        const Roi roi = FitRoi(WantedRoi(r), LimitsFor(i, engine_mask_));
        bool ok = true;
        if (roi.offset_x != before.offset_x || roi.offset_y != before.offset_y) ok &= s.cam->SetRoiOffset(roi.offset_x, roi.offset_y);
        if (r.exposure_us != s.applied.exposure_us && !r.auto_exposure) ok &= s.cam->SetExposure(r.exposure_us);
        if (r.gain_db != s.applied.gain_db && r.gain_db >= 0) ok &= s.cam->SetGain(r.gain_db);
        if (!ok) LOG_WARN("camera") << kNames[i] << ": the camera refused a setting";
        s.applied = r;
        s.readings = s.cam->Readings();
        changed = true;
    }
    if (changed && rig_) rig_->RefreshTolerance();
}

// ---------------------------------------------------------------------
// Status
// ---------------------------------------------------------------------

VisionStatus CameraManager::BlankStatus(const std::string& loan) const {
    VisionStatus v;
    v.enabled = unavailable_.empty();
    v.simulated = cfg_.driver == "sim";
    v.want_streaming = v.enabled && wanted_.streaming;
    v.loaned_to = loan;
    v.preset = wanted_.preset;
    v.presets = presets_.Names();
    for (int i = 0; i < 2; ++i) {
        CameraStatus c;
        c.name = kNames[i];
        c.upside_down = wanted_.upside_down[i];
        if (driver_) c.error = unavailable_;
        v.cameras.push_back(c);
    }
    return v;
}

void CameraManager::Publish(const Wanted& w, bool force) {
    const auto now = Clock::now();
    // Camera changes show up at once, plain numbers at 5 Hz.
    VisionStatus v;
    v.enabled = true;
    v.simulated = cfg_.driver == "sim";
    v.want_streaming = w.streaming;
    v.loaned_to = w.loan;
    v.preset = w.preset;
    v.sync = "none";
    if (rig_) {
        switch (rig_->config().sync) {
            case StereoSync::MasterSlave: v.sync = paired_ ? "cable" : "not-synced"; break;
            case StereoSync::Software: v.sync = paired_ ? "software" : "not-synced"; break;
            default: v.sync = "not-synced";
        }
    }
    const int open = (slots_[0].cam && !slots_[0].trial) + (slots_[1].cam && !slots_[1].trial);
    v.mode = open == 2 ? "stereo" : open == 1 ? "mono" : "none";
    for (int i = 0; i < 2; ++i) {
        const Slot& s = slots_[i];
        CameraStatus c;
        c.name = kNames[i];
        c.error = s.error;
        c.upside_down = s.cam ? s.upside_down : w.upside_down[i];
        if (!s.error.empty()) c.state = CameraState::Error;
        else if (!s.cam) c.state = CameraState::Absent;
        else c.state = engine_mask_ & (1 << i) ? CameraState::Streaming : CameraState::Idle;
        v.cameras.push_back(c);
    }

    {
        std::lock_guard<std::mutex> lock(m_);
        for (int i = 0; i < 2; ++i) {
            force |= v.cameras[i].state != status_.cameras[i].state || v.cameras[i].error != status_.cameras[i].error;
        }
        force |= v.sync != status_.sync || v.mode != status_.mode || v.loaned_to != status_.loaned_to;
    }
    if (!force && now < next_publish_) return;
    next_publish_ = now + kPublishEvery;

    const bool refresh = now >= next_readings_;  // auto exposure moves by itself
    if (refresh) next_readings_ = now + std::chrono::seconds(1);
    const StereoStats pairing = rig_ ? rig_->stats() : StereoStats{};
    for (int i = 0; i < 2; ++i) {
        Slot& s = slots_[i];
        CameraStatus& c = v.cameras[i];
        c.frames = s.frames;
        c.dropped = s.lost + s.unpaired;
        if (pairing.pairs > 0) c.dropped += i == 0 ? pairing.dropped_left : pairing.dropped_right;
        if (!s.cam) continue;
        if (refresh && s.applied.auto_exposure) s.readings = s.cam->Readings();
        const Roi roi = s.cam->config().roi;
        c.roi = {roi.width, roi.height, roi.offset_x, roi.offset_y};
        c.model = s.info.model;
        c.serial = s.info.serial;
        c.sensor_width = s.limits.width_max;
        c.sensor_height = s.limits.height_max;
        c.exposure_us = s.readings.exposure_us;
        c.gain_db = s.readings.gain_db;
        c.max_fps = s.readings.max_fps;
        c.auto_exposure = s.applied.auto_exposure;
        c.frame_rate_limit = s.applied.frame_rate_hz;
        if (engine_mask_ & (1 << i)) c.fps = s.meter.Update(c.frames, now);
    }
    if (rig_) {
        v.pair_hz = pair_meter_.Update(pairs_total_, now);
        v.skew_ms = pairing.skew_ms;
    }
    v.presets = presets_.Names();
    const std::string last = snapshots_.last_path();
    if (!last.empty()) v.last_snapshot = std::filesystem::path(last).filename().string();

    std::lock_guard<std::mutex> lock(m_);
    status_ = v;
    state_.SetVision(std::move(v));
}

}  // namespace turret::camera
