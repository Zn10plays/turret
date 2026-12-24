#pragma once
// Vendor-neutral camera interface. BaslerCamera implements it today; anything
// else (a mock, another vendor, the mini camera) can implement it later and be
// plugged into StereoRig or used on its own.

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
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
    std::chrono::steady_clock::time_point host_time;
    std::string camera_name;
    std::shared_ptr<const void> owner;

    bool valid() const { return data != nullptr; }
};

using FrameCallback = std::function<void(const Frame&)>;

class Camera {
public:
    virtual ~Camera() = default;

    virtual bool Open() = 0;
    virtual void Close() = 0;
    virtual bool IsOpen() const = 0;

    // Apply the full config. Must not be grabbing.
    virtual bool Configure(const CameraConfig& config) = 0;
    virtual const CameraConfig& config() const = 0;

    // Start/stop streaming. Callback runs on the camera's grab thread.
    virtual bool Start(FrameCallback callback) = 0;
    virtual void Stop() = 0;
    virtual bool IsGrabbing() const = 0;

    // Live adjustments (allowed while grabbing).
    virtual bool SetRoiOffset(int offset_x, int offset_y) = 0;
    virtual bool SetExposure(double exposure_us) = 0;
    virtual bool SoftwareTrigger() = 0;

    // Geometry changes need a restart; this does Stop/Configure/Start.
    virtual bool SetRoi(const Roi& roi);

    // Info.
    virtual CameraInfo info() const = 0;
    virtual double ResultingFrameRate() const = 0;  // what the camera says it can do
    virtual int SensorWidth() const = 0;            // max width at current binning
    virtual int SensorHeight() const = 0;

protected:
    FrameCallback callback_;  // kept so SetRoi() can restart streaming
};

const char* ToString(TriggerMode mode);

}  // namespace turret::camera
