#include "turret/motion/motion_controller.h"

#include <pthread.h>
#include <sched.h>

#include <algorithm>
#include <cmath>
#include <cstring>

#include "turret/core/log.h"

namespace turret {
namespace {

using std::chrono::milliseconds;

constexpr auto kPublishPeriod = milliseconds(50);
// Per attempt to open: enough for a motor that lost one frame, short enough
// not to hold up a loan or shutdown. Motors still booting get the next retry.
constexpr int kInitAttempts = 3;
constexpr auto kLoanTimeout = std::chrono::seconds(5);
// Above normal threads (cameras, web), below the kernel's own (50).
constexpr int kRealtimePriority = 10;

AxisStatus ToStatus(const AxisState& s, const AxisConfig& c) {
    AxisStatus out;
    out.online = s.online;
    out.position = s.position;
    out.velocity = s.velocity;
    out.torque = s.torque;
    out.temperature = s.temperature;
    out.voltage = s.voltage;
    out.command_velocity = s.command_velocity;
    out.target = s.target;
    out.min_rev = c.min_rev;
    out.max_rev = c.max_rev;
    out.control = ToString(s.control);
    out.motor_mode = s.mode;
    out.motor_fault = s.fault;
    return out;
}

AxisPair Position(const Gimbal& g) { return {g.yaw().position, g.pitch().position}; }
void AddPose(PoseHistory* poses, PoseHistory::Clock::time_point t, const Gimbal& g) {
    const AxisState &y = g.yaw(), &p = g.pitch();
    if (!poses || !std::isfinite(y.position + p.position + y.velocity + p.velocity)) return;
    poses->Add(t, {y.position, p.position, y.velocity, p.velocity});
}
bool Online(const Gimbal& g) { return g.yaw().online && g.pitch().online; }

bool SameTrigger(const TriggerStatus& a, const TriggerStatus& b) {
    return a.value == b.value && a.duty == b.duty && a.source == b.source &&
           a.available == b.available && a.error == b.error;
}

std::vector<SourceId> Ids(const std::vector<ControlSource*>& sources) {
    std::vector<SourceId> ids;
    for (const ControlSource* s : sources) ids.push_back(s->id());
    return ids;
}

double Ms(std::chrono::steady_clock::duration d) {
    return std::chrono::duration<double, std::milli>(d).count();
}

}  // namespace

MotionController::MotionController(const MotionConfig& config, BusFactory open_bus,
                                   StateStore& state, MotionCommandQueue& commands,
                                   std::vector<ControlSource*> sources, MotionOutputs outputs)
    : config_(config), open_bus_(std::move(open_bus)), store_(state), commands_(commands),
      sources_(std::move(sources)), outputs_(outputs), arbiter_(Ids(sources_), config.lost_source_disarm_s),
      inputs_(sources_.size()), guard_(config.position_file, config.check_position, config.gimbal.yaw, config.gimbal.pitch) {
    status_.simulated = config_.driver == "sim";
    status_.fault = "starting";
    status_.yaw = ToStatus({}, config_.gimbal.yaw);
    status_.pitch = ToStatus({}, config_.gimbal.pitch);
    if (outputs_.trigger) status_.trigger = outputs_.trigger->status();
    store_.SetMotion(status_);
}

MotionController::~MotionController() { Stop(); }

// ---------------------------------------------------------------------
// Thread
// ---------------------------------------------------------------------

void MotionController::Start() {
    std::lock_guard<std::mutex> l(m_);
    if (running_) return;
    stop_ = false;
    running_ = true;
    thread_ = std::thread(&MotionController::Loop, this);
}

void MotionController::Stop() {
    {
        std::lock_guard<std::mutex> l(m_);
        stop_ = true;
    }
    cv_.notify_all();
    if (thread_.joinable()) thread_.join();
    // The thread is gone (or never ran), so its state is ours.
    CloseBus();
    if (status_.state != MotionState::OnLoan) {
        status_.state = MotionState::Unavailable;
        status_.fault = "stopped";
    }
    status_.active_source = SourceId::None;
    Publish(Clock::now(), true);
}

void MotionController::Loop() {
    pthread_setname_np(pthread_self(), "motion");
    sched_param param{};
    param.sched_priority = kRealtimePriority;
    if (const int err = pthread_setschedparam(pthread_self(), SCHED_FIFO, &param)) {
        LOG_WARN("motion") << "no real-time priority (" << std::strerror(err)
                           << "); timing may suffer under load";
    }

    const auto period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / config_.gimbal.control_rate_hz));
    auto next = Clock::now();
    window_start_ = next;
    while (true) {
        const auto start = Clock::now();
        const bool timed = Step(start);
        const auto end = Clock::now();
        next += period;
        if (!timed) {
            next = end + period;
        } else {
            CountCycle(start, end);
            if (end > next) {
                // Late: carry on from here instead of catching up in a burst.
                ++status_.overruns;
                next = end;
            }
        }
        std::unique_lock<std::mutex> l(m_);
        if (cv_.wait_until(l, next, [this] { return stop_; })) break;
    }

    std::lock_guard<std::mutex> l(m_);
    running_ = false;
    for (auto& r : loans_) { r->done = true; r->why = "motion control is shutting down"; }
    loans_.clear();
    cv_.notify_all();
}

void MotionController::CountCycle(Clock::time_point start, Clock::time_point end) {
    ++window_cycles_;
    window_worst_ms_ = std::max(window_worst_ms_, Ms(end - start));
    // Visible at once when it is a new worst, forgotten after a second.
    status_.loop_worst_ms = std::max(status_.loop_worst_ms, window_worst_ms_);
    const double elapsed = std::chrono::duration<double>(end - window_start_).count();
    if (elapsed < 1.0) return;
    status_.loop_hz = window_cycles_ / elapsed;
    status_.loop_worst_ms = window_worst_ms_;
    window_start_ = end;
    window_cycles_ = 0;
    window_worst_ms_ = 0;
}

// ---------------------------------------------------------------------
// One cycle
// ---------------------------------------------------------------------

bool MotionController::Step(Clock::time_point now) {
    last_step_ = now;
    step_began_ = Clock::now();
    stepped_ = true;
    bool timed = !ServeLoans(now);
    try {
        if (status_.state == MotionState::Unavailable && now >= next_open_) {
            TryOpen(now);
            timed = false;
        }
        Control(now);
    } catch (const std::exception& e) {
        GoUnavailable(e.what());
        timed = false;
    } catch (...) {
        GoUnavailable("unknown error");
        timed = false;
    }
    if (!gimbal_) SetTrigger(0, SourceId::None);  // the output wants to hear of us every cycle
    Publish(now, false);
    return timed;
}

void MotionController::Control(Clock::time_point now) {
    std::vector<MotionCommand> commands = commands_.Drain();
    // Not a movement, so it does not concern the arbiter.
    for (auto c = commands.begin(); c != commands.end();) {
        if (c->type != MotionCommand::Type::ConfirmPosition) { ++c; continue; }
        ConfirmPosition(*c);
        c = commands.erase(c);
    }
    for (size_t i = 0; i < sources_.size(); ++i) inputs_[i] = sources_[i]->Read(now);
    const bool was_armed = gimbal_ && gimbal_->armed();
    const Arbiter::Decision d = arbiter_.Step(now, inputs_, commands, was_armed);
    if (d.tracker_overridden) {
        for (ControlSource* s : sources_) if (s->id() == SourceId::Tracker) s->Overridden();
    }

    if (!gimbal_) return;  // Unavailable / OnLoan: commands are gone, on purpose

    const SourceId previous = status_.active_source;
    if (d.disarm) {
        if (was_armed) LOG_INFO("motion") << "disarmed: " << d.disarm_reason;
        gimbal_->Disarm();
        // Clears a Fault too, but only once the motors are fine again.
        if (was_armed || gimbal_->healthy()) {
            status_.state = MotionState::Safe;
            status_.fault.clear();
        }
    }
    if (d.brake) gimbal_->Brake();
    if (!d.arm_refused.empty() && !gimbal_->armed()) {
        status_.fault = "arm refused: " + d.arm_refused;
        LOG_WARN("motion") << status_.fault;
    }
    for (const MotionCommand& c : d.commands) {
        switch (c.type) {
            case MotionCommand::Type::Arm:
                if (gimbal_->armed()) break;
                if (!guard_.reason().empty()) {
                    status_.fault = "arm refused: check and confirm the position first";
                    LOG_WARN("motion") << status_.fault;
                    break;
                }
                gimbal_->Arm();
                if (gimbal_->armed()) {
                    status_.state = MotionState::Armed;
                    status_.fault.clear();
                    LOG_INFO("motion") << "armed by " << ToString(c.source);
                } else {
                    status_.fault = "arm refused: " + gimbal_->fault_message();
                    LOG_WARN("motion") << status_.fault;
                }
                break;
            case MotionCommand::Type::Home:
                if (gimbal_->armed()) gimbal_->Home();
                break;
            case MotionCommand::Type::Goto:
                if (gimbal_->armed()) gimbal_->SetTarget(c.yaw_rev, c.pitch_rev);
                break;
            case MotionCommand::Type::Disarm:
            case MotionCommand::Type::ConfirmPosition:
                break;  // handled above
        }
    }
    // For an aim point the velocity is 0: it ends whatever a stick asked for.
    const bool stick = d.kind == SourceInput::Kind::Velocity;
    gimbal_->SetVelocity(stick ? d.yaw_vel : 0, stick ? d.pitch_vel : 0);
    if (d.kind == SourceInput::Kind::Nudge) gimbal_->NudgeAim(d.yaw, d.pitch);
    if (d.kind == SourceInput::Kind::Aim) gimbal_->SetAim(d.yaw, d.pitch, d.yaw_vel, d.pitch_vel);

    const bool armed = gimbal_->armed();
    status_.active_source = armed ? d.active : SourceId::None;
    const bool first = last_update_ == Clock::time_point{};
    const auto began = Clock::now();
    gimbal_->Update(first ? 0.0 : std::chrono::duration<double>(now - last_update_).count());
    const auto took = Clock::now() - began;
    last_update_ = now;
    SetTrigger(gimbal_->armed() ? d.trigger : 0, d.trigger_source);

    const PositionLost lost = gimbal_->TakePositionLost();
    guard_.Lost(lost);
    if (outputs_.poses && !lost.empty()) outputs_.poses->Clear();
    if (Online(*gimbal_)) {
        guard_.Track(now, armed, Position(*gimbal_));
        // The motors measured somewhere between question and answer.
        AddPose(outputs_.poses, now + (began - step_began_) + took / 2, *gimbal_);
    }

    if (armed && !gimbal_->armed()) {
        status_.state = MotionState::Fault;
        status_.fault = gimbal_->fault_message();
        status_.active_source = SourceId::None;
        LOG_ERROR("motion") << "tripped: " << status_.fault;
    }
    if (!gimbal_->responding()) {
        GoUnavailable("a motor stopped replying");
        return;
    }
    if (armed && status_.active_source != previous) {
        if (status_.active_source == SourceId::None) {
            LOG_WARN("motion") << (previous == SourceId::Tracker ? "nobody there to watch the tracker"
                                                                 : std::string(ToString(previous)) + " lost")
                               << ": holding, disarm in " << config_.lost_source_disarm_s << " s";
        } else if (previous != SourceId::None) {
            LOG_INFO("motion") << ToString(status_.active_source) << " took over from "
                               << ToString(previous);
        }
    }
}

void MotionController::SetTrigger(double value, SourceId source) {
    if (!(value > 0)) { value = 0; source = SourceId::None; }
    if (outputs_.trigger) {
        outputs_.trigger->Set(value);
        status_.trigger = outputs_.trigger->status();
    }
    if (value > 0 && trigger_ == 0) LOG_INFO("motion") << "trigger pressed by " << ToString(source);
    if (value == 0 && trigger_ > 0) LOG_INFO("motion") << "trigger released";
    trigger_ = value;
    status_.trigger.source = source;
}

void MotionController::ConfirmPosition(const MotionCommand& c) {
    if (!gimbal_ || gimbal_->armed() || !Online(*gimbal_) || guard_.reason().empty()) return;
    if (guard_.Confirm({c.yaw_rev, c.pitch_rev}, Position(*gimbal_))) {
        if (status_.state == MotionState::Safe) status_.fault.clear();
    } else if (status_.state == MotionState::Safe) {
        status_.fault = "not confirmed: the axes have moved, look again";
    }
}

// ---------------------------------------------------------------------
// Opening and closing the bus
// ---------------------------------------------------------------------

void MotionController::TryOpen(Clock::time_point now) {
    next_open_ = now + std::chrono::duration_cast<Clock::duration>(
                           std::chrono::duration<double>(config_.retry_s));
    std::string why;
    try {
        bus_ = open_bus_();
        if (!bus_) throw std::runtime_error("no motor bus");
        gimbal_ = std::make_unique<Gimbal>(config_.gimbal, *bus_);
        if (!gimbal_->Initialize(kInitAttempts)) why = gimbal_->fault_message();
    } catch (const std::exception& e) {
        why = *e.what() ? e.what() : "cannot open the motor bus";
    } catch (...) {
        why = "cannot open the motor bus";
    }
    if (!why.empty()) {
        GoUnavailable(why);
        return;
    }
    guard_.Opened(Position(*gimbal_));
    last_update_ = {};
    // Opening takes a while; an Arm sent meanwhile was not meant for now.
    commands_.Drain();
    status_.state = MotionState::Safe;
    status_.fault = interrupted_.empty() ? "" : "was disarmed: " + interrupted_;
    interrupted_.clear();
    logged_reason_.clear();
    LOG_INFO("motion") << "motors ready";
}

void MotionController::CloseBus() {
    SetTrigger(0, SourceId::None);  // first: the rest may take a moment
    if (outputs_.poses) outputs_.poses->Clear();
    if (gimbal_) {
        gimbal_->Disarm();
        try {
            // Usually once; again if a stop frame was not acknowledged.
            for (int i = 0; i < 3; ++i) {
                gimbal_->Update();
                if (gimbal_->yaw().online && gimbal_->pitch().online) break;
            }
        } catch (...) {
            // Bus gone: the moteus watchdog stops the motors.
        }
        guard_.Lost(gimbal_->TakePositionLost());
        if (Online(*gimbal_)) {
            const bool at_rest = std::abs(gimbal_->yaw().velocity) < 0.01 &&
                                 std::abs(gimbal_->pitch().velocity) < 0.01;
            guard_.Closing(at_rest, Position(*gimbal_));
        }
    }
    gimbal_.reset();
    bus_.reset();
    status_.yaw.online = status_.pitch.online = false;
}

void MotionController::GoUnavailable(const std::string& why) {
    if (status_.state == MotionState::Armed) interrupted_ = why;
    if (status_.state == MotionState::Fault) interrupted_ = status_.fault;
    // Keep which motor answered visible: it helps to find wiring mistakes.
    const bool yaw_online = gimbal_ && gimbal_->yaw().online;
    const bool pitch_online = gimbal_ && gimbal_->pitch().online;
    CloseBus();
    status_.yaw.online = yaw_online;
    status_.pitch.online = pitch_online;
    // next_open_ stays: at once if the bus had been up for a while, but no
    // rapid reopening if it fails straight after every open.
    status_.state = MotionState::Unavailable;
    status_.fault = why;
    status_.active_source = SourceId::None;
    if (why != logged_reason_) {
        logged_reason_ = why;
        LOG_WARN("motion") << "motors unavailable: " << why << " (retrying every "
                           << config_.retry_s << " s)";
    }
}

// ---------------------------------------------------------------------
// Loans
// ---------------------------------------------------------------------

bool MotionController::Release(const std::string& borrower, std::string* why) {
    auto r = std::make_shared<LoanRequest>();
    r->borrower = borrower.empty() ? "unknown" : borrower;
    RunLoanRequest(r);
    if (!r->ok && why) *why = r->why;
    return r->ok;
}

void MotionController::Reclaim() { RunLoanRequest(std::make_shared<LoanRequest>()); }

void MotionController::RunLoanRequest(const std::shared_ptr<LoanRequest>& r) {
    std::unique_lock<std::mutex> l(m_);
    if (stop_) { r->why = "motion control is stopped"; return; }
    // Between construction and Start() the state belongs to no thread yet.
    if (!running_ && !stepped_) { r->why = "motion control is still starting"; return; }
    loans_.push_back(r);
    if (!running_) {  // no thread, so the caller drives Step() itself
        l.unlock();
        ServeLoans(last_step_);
        return;
    }
    if (cv_.wait_for(l, kLoanTimeout, [&] { return r->done; })) return;
    if (r->taken) {  // being carried out right now
        cv_.wait(l, [&] { return r->done; });
    } else if (!r->borrower.empty()) {
        r->cancelled = true;
        r->why = "motion control is not responding";
    }  // a Reclaim stays queued: the motors must come back eventually
}

// Returns true if there was anything to do.
bool MotionController::ServeLoans(Clock::time_point now) {
    std::deque<std::shared_ptr<LoanRequest>> requests;
    {
        std::lock_guard<std::mutex> l(m_);
        if (loans_.empty()) return false;
        requests.swap(loans_);
        for (auto& r : requests) r->taken = !r->cancelled;
    }
    for (auto& r : requests) {
        if (r->cancelled) continue;
        std::string why;
        if (r->borrower.empty()) {
            if (status_.state == MotionState::OnLoan) {
                LOG_INFO("motion") << "motors returned by " << status_.loaned_to;
                status_.loaned_to.clear();
                status_.state = MotionState::Unavailable;
                status_.fault = "reopening";
                TryOpen(now);
            }
        } else if (status_.state == MotionState::Armed) {
            why = "the gimbal is armed; disarm it first";
        } else if (status_.state == MotionState::OnLoan) {
            why = "the motors are already lent to " + status_.loaned_to;
        } else {
            CloseBus();
            status_.state = MotionState::OnLoan;
            status_.fault.clear();
            status_.loaned_to = r->borrower;
            status_.active_source = SourceId::None;
            interrupted_.clear();
            logged_reason_.clear();
            LOG_INFO("motion") << "motors lent to " << r->borrower;
        }
        Publish(now, true);
        std::lock_guard<std::mutex> l(m_);
        r->ok = why.empty();
        r->why = why;
        r->done = true;
        cv_.notify_all();
    }
    return true;
}

// ---------------------------------------------------------------------
// Status
// ---------------------------------------------------------------------

void MotionController::Publish(Clock::time_point now, bool force) {
    const bool changed = status_.state != published_.state || status_.fault != published_.fault ||
                         status_.active_source != published_.active_source ||
                         status_.loaned_to != published_.loaned_to ||
                         !SameTrigger(status_.trigger, published_.trigger) ||
                         guard_.reason() != published_.confirm_position;
    if (!force && !changed && now < next_publish_) return;
    if (gimbal_) {
        status_.yaw = ToStatus(gimbal_->yaw(), gimbal_->config().yaw);
        status_.pitch = ToStatus(gimbal_->pitch(), gimbal_->config().pitch);
    }
    status_.confirm_position = guard_.reason();
    next_publish_ = now + kPublishPeriod;
    published_ = status_;
    store_.SetMotion(status_);
}

}  // namespace turret
