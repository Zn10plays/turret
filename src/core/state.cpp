#include "turret/core/state.h"

namespace turret {

const char* ToString(MotionState s) {
    switch (s) {
        case MotionState::Unavailable: return "unavailable";
        case MotionState::Safe: return "safe";
        case MotionState::Armed: return "armed";
        case MotionState::Fault: return "fault";
        case MotionState::OnLoan: return "on_loan";
    }
    return "?";
}

const char* ToString(SourceId s) {
    switch (s) {
        case SourceId::None: return "none";
        case SourceId::Ps4: return "ps4";
        case SourceId::Web: return "web";
        case SourceId::Tracker: return "tracker";
    }
    return "?";
}

const char* ToString(TrackState s) {
    switch (s) {
        case TrackState::Off: return "off";
        case TrackState::Acquire: return "acquire";
        case TrackState::Track: return "track";
        case TrackState::Coast: return "coast";
        case TrackState::Reacquire: return "reacquire";
    }
    return "?";
}

const char* ToString(CameraState s) {
    switch (s) {
        case CameraState::Absent: return "absent";
        case CameraState::Idle: return "idle";
        case CameraState::Streaming: return "streaming";
        case CameraState::Error: return "error";
    }
    return "?";
}

}  // namespace turret
