#pragma once
// Vendor-neutral camera interface. BaslerCamera implements it today; anything
// else (SimCamera, another vendor, the mini camera) can implement it and be
// plugged into StereoRig or used on its own.
//
// Threads: every call may come from any thread, except that a camera must not
// be destroyed from its own frame callback. Stop() called from the callback
// only asks the grab loop to end; the next Stop()/Close()/Start() from another
// thread finishes the job.

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace turret::camera {

// Region of interest in *binned* sensor pixels.
// width/height == 0 -> full sensor. offset < 0 -> centred on that axis.
struct Roi {
    int width = 0;
    int height = 0;
    int offset_x = -1;
    int offset_y = -1;
};

enum class TriggerMode {
    FreeRun,   // camera runs at its own (max or configured) rate
    Software,  // frame starts on ExecuteSoftwareTrigger()
    Hardware,  // frame starts on an edge on `trigger_line`
};

struct CameraConfig {
    // Device selection: serial wins; if empty, the N-th enumerated device.
    std::string serial;
    int device_index = 0;
    std::string name = "cam";        // label used in logs / frames

    // Image format & geometry. Binning is applied before the ROI.
    std::string pixel_format = "Mono8";
    Roi roi;
    int binning_h = 1;
    int binning_v = 1;
    // Turn images and positions by 180 degrees. Done by UprightCamera; the
    // implementations themselves ignore it.
    bool upside_down = false;

    // Exposure / gain. NaN-like negative values mean "leave as is".
    double exposure_us = 2000.0;
    double gain_db = -1.0;
    bool auto_exposure = false;

    // Rate. <= 0 -> as fast as the sensor/ROI/link allows.
    double frame_rate_hz = 0.0;

    // Triggering.
    TriggerMode trigger = TriggerMode::FreeRun;
    std::string trigger_line = "Line1";
    std::string trigger_activation = "RisingEdge";
    // If set, drive this line with ExposureActive (use as a sync master).
    std::string strobe_line;

    // Transport / buffering.
    int buffer_count = 16;
    bool latest_image_only = false;  // drop old frames instead of queueing
    bool max_throughput = true;      // lift USB3 throughput limit etc.
    int gige_packet_size = 0;        // 0 = leave as is (GigE only)
    int gige_inter_packet_delay = -1;// <0 = leave as is (GigE only)

    // Any other GenICam feature, applied last, e.g.
    // {"SensorReadoutMode", "Fast"}, {"DecimationVertical", "2"}.
    // Values are parsed as bool/int/float/enum based on the node type.
    std::vector<std::pair<std::string, std::string>> extra_params;
};

struct CameraInfo {
    std::string serial;
    std::string model;
    std::string vendor;
    std::string device_class;  // e.g. BaslerUsb, BaslerGigE
    std::string user_name;
};

// One image. `data` stays valid for as long as any copy of the Frame (via
// `owner`) is alive; holding frames for long ties up driver buffers.
struct Frame {
    const uint8_t* data = nullptr;
    size_t size = 0;
    int width = 0;
    int height = 0;
    int offset_x = 0;
    int offset_y = 0;
    size_t stride = 0;
    std::string pixel_format;
    uint64_t device_timestamp = 0;  // camera clock ticks
    uint64_t frame_number = 0;
    std::chrono::steady_clock::time_point host_time;      // arrival
    std::chrono::steady_clock::time_point exposure_time;  // middle of the exposure, as well as known
    std::string camera_name;
    std::shared_ptr<const void> owner;

    bool valid() const { return data != nullptr; }
};

// Counts the Frames a camera has handed out, so Close() can wait for them.
// Used by implementations: wrap Frame::owner with Track().
class FrameLedger {
public:
    FrameLedger() : state_(std::make_shared<State>()) {}
    std::shared_ptr<const void> Track(std::shared_ptr<const void> owner);
    bool WaitAllReleased(std::chrono::milliseconds timeout) const;
    int outstanding() const;

private:
    struct State {
        std::mutex mutex;
        std::condition_variable cv;
        int count = 0;
    };
    struct Token;
    std::shared_ptr<State> state_;
};

// What the hardware accepts, at the current binning. Known once open.
struct CameraLimits {
    int width_max = 0, height_max = 0;  // full sensor; 0 = unknown
    int width_min = 1, height_min = 1;
    int width_inc = 1, height_inc = 1;
    int offset_x_inc = 1, offset_y_inc = 1;
};

// `wanted` resolved to an ROI the sensor accepts: full size and centring
// filled in, clamped, rounded to the increments.
Roi FitRoi(const Roi& wanted, const CameraLimits& limits);

// Values as the camera reports them now (they move with auto exposure).
struct CameraReadings {
    double exposure_us = 0;
    double gain_db = 0;
    double max_fps = 0;
};

using FrameCallback = std::function<void(const Frame&)>;

class Camera {
public:
    virtual ~Camera() = default;

    virtual bool Open() = 0;
    // Stops, then waits (up to 1 s) for Frames still held elsewhere. A Frame
    // held even longer stays valid: it keeps its buffer and the driver alive.
    virtual void Close() = 0;
    virtual bool IsOpen() const = 0;
    // The device is gone (unplugged). Close() it; it will not come back.
    virtual bool IsRemoved() const = 0;
    virtual std::string last_error() const = 0;

    // Apply the full config. Must not be grabbing. config() afterwards holds
    // what was really applied (ROI after centring and rounding).
    virtual bool Configure(const CameraConfig& config) = 0;
    virtual CameraConfig config() const = 0;

    // Start/stop streaming. Callback runs on the camera's grab thread.
    virtual bool Start(FrameCallback callback) = 0;
    virtual void Stop() = 0;
    // Also false after the grab loop ended by itself (device removed).
    virtual bool IsGrabbing() const = 0;

    // Live adjustments (allowed while grabbing).
    virtual bool SetRoiOffset(int offset_x, int offset_y) = 0;
    virtual bool SetExposure(double exposure_us) = 0;
    virtual bool SetGain(double gain_db) = 0;
    virtual bool SoftwareTrigger() = 0;

    // Geometry changes need a restart; this does Stop/Configure/Start.
    // Not from the frame callback.
    virtual bool SetRoi(const Roi& roi);

    // Info.
    virtual CameraInfo info() const = 0;
    virtual double ResultingFrameRate() const = 0;  // what the camera says it can do
    virtual int SensorWidth() const = 0;            // max width at current binning
    virtual int SensorHeight() const = 0;
    virtual CameraLimits limits() const = 0;
    virtual CameraReadings Readings() const = 0;

protected:
    FrameCallback callback_;  // kept so SetRoi() can restart streaming
};

const char* ToString(TriggerMode mode);

}  // namespace turret::camera
