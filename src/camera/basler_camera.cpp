#include "turret/camera/basler_camera.h"

#include <atomic>
#include <chrono>

#include "turret/camera/device_clock.h"
#include "turret/core/log.h"

#ifdef TURRET_HAVE_PYLON
#include <pylon/PylonIncludes.h>
#include <pylon/BaslerUniversalInstantCamera.h>
#endif

namespace turret::camera {

#ifdef TURRET_HAVE_PYLON
// =====================================================================
// pylon implementation
// =====================================================================

namespace {

// Ref-counted PylonInitialize/PylonTerminate.
class PylonRuntime {
public:
    static void Acquire() {
        std::lock_guard<std::mutex> lock(mutex());
        if (count()++ == 0) Pylon::PylonInitialize();
    }
    static void Release() {
        std::lock_guard<std::mutex> lock(mutex());
        if (--count() == 0) Pylon::PylonTerminate();
    }

private:
    static std::mutex& mutex() { static std::mutex m; return m; }
    static int& count() { static int c = 0; return c; }
};

// Keeps a grabbed buffer, and the pylon runtime it needs, alive for a Frame.
struct HeldResult {
    std::shared_ptr<PylonSession> session;  // declared first = released last
    Pylon::CGrabResultPtr result;
};

// --- small GenICam helpers: try each name until one is writable ---------
bool SetInt(GenApi::INodeMap& nm, std::initializer_list<const char*> names, int64_t v) {
    for (const char* n : names) {
        Pylon::CIntegerParameter p(nm, n);
        if (p.TrySetValue(v, Pylon::IntegerValueCorrection_Nearest)) return true;
    }
    return false;
}

bool SetFloat(GenApi::INodeMap& nm, std::initializer_list<const char*> names, double v) {
    for (const char* n : names) {
        Pylon::CFloatParameter p(nm, n);
        if (p.TrySetValue(v, Pylon::FloatValueCorrection_ClipToRange)) return true;
    }
    return false;
}

bool SetEnum(GenApi::INodeMap& nm, const char* name, const char* value) {
    Pylon::CEnumParameter p(nm, name);
    return p.TrySetValue(value);
}

bool SetBool(GenApi::INodeMap& nm, const char* name, bool v) {
    Pylon::CBooleanParameter p(nm, name);
    return p.TrySetValue(v);
}

int64_t GetInt(GenApi::INodeMap& nm, const char* name, int64_t fallback = 0) {
    Pylon::CIntegerParameter p(nm, name);
    return p.GetValueOrDefault(fallback);
}

double GetFloat(GenApi::INodeMap& nm, std::initializer_list<const char*> names) {
    for (const char* n : names) {
        Pylon::CFloatParameter p(nm, n);
        if (p.IsReadable()) return p.GetValue();
    }
    return 0.0;
}

void FindDevices(Pylon::DeviceInfoList_t& out, bool usb_only) {
    auto& factory = Pylon::CTlFactory::GetInstance();
    if (!usb_only) { factory.EnumerateDevices(out); return; }
    Pylon::DeviceInfoList_t filter;
    filter.push_back(Pylon::CDeviceInfo().SetDeviceClass(Pylon::BaslerUsbDeviceClass));
    factory.EnumerateDevices(out, filter);
}

CameraInfo ToInfo(const Pylon::CDeviceInfo& d) {
    CameraInfo i;
    i.serial = d.GetSerialNumber().c_str();
    i.model = d.GetModelName().c_str();
    i.vendor = d.GetVendorName().c_str();
    i.device_class = d.GetDeviceClass().c_str();
    i.user_name = d.GetUserDefinedName().c_str();
    return i;
}

// Offsets shrink the reported maximum width, hence WidthMax/HeightMax.
void ReadLimits(GenApi::INodeMap& nm, CameraLimits& l) {
    Pylon::CIntegerParameter w(nm, "Width"), h(nm, "Height"), x(nm, "OffsetX"), y(nm, "OffsetY");
    l.width_max = static_cast<int>(GetInt(nm, "WidthMax", w.GetMax()));
    l.height_max = static_cast<int>(GetInt(nm, "HeightMax", h.GetMax()));
    l.width_min = static_cast<int>(w.GetMin());
    l.height_min = static_cast<int>(h.GetMin());
    l.width_inc = static_cast<int>(w.GetInc());
    l.height_inc = static_cast<int>(h.GetInc());
    if (x.IsReadable()) l.offset_x_inc = static_cast<int>(x.GetInc());
    if (y.IsReadable()) l.offset_y_inc = static_cast<int>(y.GetInc());
}

}  // namespace

PylonSession::PylonSession() { PylonRuntime::Acquire(); }
PylonSession::~PylonSession() { PylonRuntime::Release(); }

struct BaslerCamera::Impl {
    // Must be constructed before / destroyed after camera.
    std::shared_ptr<PylonSession> session = std::make_shared<PylonSession>();
    Pylon::CBaslerUniversalInstantCamera camera;
    // For the time stamps. Read here now and then, because the grab loop must
    // not wait for the camera.
    std::atomic<double> exposure_us{0}, readout_us{0};
    void NoteTiming() {
        auto& nm = camera.GetNodeMap();
        exposure_us = GetFloat(nm, {"ExposureTime", "ExposureTimeAbs"});
        readout_us = GetFloat(nm, {"SensorReadoutTime", "ReadoutTimeAbs"});
    }
};

bool BaslerCamera::Available() { return true; }

std::vector<CameraInfo> BaslerCamera::ListDevices(bool usb_only) {
    PylonSession session;
    std::vector<CameraInfo> out;
    try {
        Pylon::DeviceInfoList_t devices;
        FindDevices(devices, usb_only);
        for (const auto& d : devices) out.push_back(ToInfo(d));
    } catch (const Pylon::GenericException& e) {
        LOG_WARN("camera") << "device search failed: " << e.GetDescription();
    }
    return out;
}

BaslerCamera::BaslerCamera(CameraConfig config)
    : impl_(std::make_unique<Impl>()), config_(std::move(config)) {}

BaslerCamera::~BaslerCamera() { Close(); }

bool BaslerCamera::Fail(const std::string& what) const {
    std::string name;
    {
        std::lock_guard<std::recursive_mutex> lock(device_);
        name = config_.name;
    }
    LOG_WARN("camera") << name << ": " << what;
    std::lock_guard<std::mutex> lock(error_mutex_);
    last_error_ = what;
    return false;
}

std::string BaslerCamera::last_error() const {
    std::lock_guard<std::mutex> lock(error_mutex_);
    return last_error_;
}

CameraConfig BaslerCamera::config() const {
    std::lock_guard<std::recursive_mutex> lock(device_);
    return config_;
}

CameraLimits BaslerCamera::limits() const {
    std::lock_guard<std::recursive_mutex> lock(device_);
    return limits_;
}

bool BaslerCamera::Open() {
    std::lock_guard<std::recursive_mutex> life(lifecycle_);
    std::lock_guard<std::recursive_mutex> lock(device_);
    if (open_) return true;
    try {
        auto& factory = Pylon::CTlFactory::GetInstance();
        Pylon::DeviceInfoList_t devices;
        const Pylon::CDeviceInfo* chosen = nullptr;
        if (!config_.serial.empty()) {
            for (const bool usb_only : {true, false}) {
                devices.clear();
                FindDevices(devices, usb_only);
                for (const auto& d : devices) {
                    if (config_.serial == d.GetSerialNumber().c_str()) { chosen = &d; break; }
                }
                if (chosen) break;
            }
        } else {
            FindDevices(devices, false);
            const int i = config_.device_index;
            if (i >= 0 && i < static_cast<int>(devices.size())) chosen = &devices[i];
        }
        if (!chosen) {
            return Fail("camera not found (serial '" + config_.serial + "', index " +
                        std::to_string(config_.device_index) + ", " +
                        std::to_string(devices.size()) + " device(s) present)");
        }

        impl_->camera.Attach(factory.CreateDevice(*chosen));
        impl_->camera.Open();
        removed_ = false;
        open_ = true;
        ReadLimits(impl_->camera.GetNodeMap(), limits_);
        const auto i = ToInfo(impl_->camera.GetDeviceInfo());
        LOG_INFO("camera") << config_.name << ": opened " << i.model << " s/n " << i.serial
                           << " (" << i.device_class << ")";
        return true;
    } catch (const Pylon::GenericException& e) {
        Fail(std::string("open failed: ") + e.GetDescription());
        open_ = false;
        try {  // leave nothing attached, or the next Open() would trip over it
            impl_->camera.DestroyDevice();
        } catch (const Pylon::GenericException&) {
        }
        return false;
    }
}

void BaslerCamera::Close() {
    if (grab_thread_id_ == std::this_thread::get_id()) { Stop(); return; }
    std::lock_guard<std::recursive_mutex> life(lifecycle_);
    Stop();
    if (!open_) return;
    if (!ledger_.WaitAllReleased(std::chrono::seconds(1))) {
        LOG_WARN("camera") << config().name << ": closing while " << ledger_.outstanding()
                           << " image(s) are still in use";
    }
    std::lock_guard<std::recursive_mutex> lock(device_);
    open_ = false;
    try {
        if (impl_->camera.IsPylonDeviceAttached()) {
            if (impl_->camera.IsOpen()) impl_->camera.Close();
            impl_->camera.DestroyDevice();
        }
    } catch (const Pylon::GenericException& e) {
        LOG_WARN("camera") << config_.name << ": close: " << e.GetDescription();
    }
}

bool BaslerCamera::IsRemoved() const {
    if (removed_) return true;
    std::lock_guard<std::recursive_mutex> lock(device_);
    return open_ && impl_->camera.IsCameraDeviceRemoved();
}

bool BaslerCamera::Configure(const CameraConfig& cfg) {
    if (grab_thread_id_ == std::this_thread::get_id()) return Fail("configure: called from the frame callback");
    std::lock_guard<std::recursive_mutex> life(lifecycle_);
    std::lock_guard<std::recursive_mutex> lock(device_);
    if (!open_) return Fail("configure: camera not open");
    if (grabbing_) return Fail("configure: stop grabbing first");

    config_ = cfg;
    const char* tag = config_.name.c_str();
    try {
        auto& nm = impl_->camera.GetNodeMap();

        // --- Format -----------------------------------------------------
        if (!SetEnum(nm, "PixelFormat", cfg.pixel_format.c_str())) {
            LOG_WARN("camera") << tag << ": pixel format " << cfg.pixel_format
                               << " not supported, keeping current";
        }
        // Frames are labelled with this, so record what is really in use.
        Pylon::CEnumParameter format(nm, "PixelFormat");
        if (format.IsReadable()) config_.pixel_format = format.GetValue().c_str();

        // --- Binning (changes the max ROI, so before the ROI) -------------
        SetEnum(nm, "BinningSelector", "Sensor");
        SetInt(nm, {"BinningHorizontal"}, cfg.binning_h);
        SetInt(nm, {"BinningVertical"}, cfg.binning_v);

        // --- ROI: zero offsets, size, then offsets ----------------------
        SetInt(nm, {"OffsetX"}, 0);
        SetInt(nm, {"OffsetY"}, 0);
        Pylon::CIntegerParameter width(nm, "Width"), height(nm, "Height");
        const int64_t max_w = width.GetMax(), max_h = height.GetMax();
        width.TrySetValue(cfg.roi.width > 0 ? cfg.roi.width : max_w,
                          Pylon::IntegerValueCorrection_Nearest);
        height.TrySetValue(cfg.roi.height > 0 ? cfg.roi.height : max_h,
                           Pylon::IntegerValueCorrection_Nearest);
        const int64_t w = width.GetValue(), h = height.GetValue();
        SetInt(nm, {"OffsetX"}, cfg.roi.offset_x >= 0 ? cfg.roi.offset_x : (max_w - w) / 2);
        SetInt(nm, {"OffsetY"}, cfg.roi.offset_y >= 0 ? cfg.roi.offset_y : (max_h - h) / 2);
        // Record what was actually applied (centring, increments) so later
        // live moves start from the real position.
        config_.roi.width = static_cast<int>(w);
        config_.roi.height = static_cast<int>(h);
        config_.roi.offset_x = static_cast<int>(GetInt(nm, "OffsetX"));
        config_.roi.offset_y = static_cast<int>(GetInt(nm, "OffsetY"));

        ReadLimits(nm, limits_);

        // --- Exposure / gain ---------------------------------------------
        SetEnum(nm, "ExposureMode", "Timed");
        SetEnum(nm, "ExposureAuto", cfg.auto_exposure ? "Continuous" : "Off");
        if (!cfg.auto_exposure && cfg.exposure_us > 0) {
            SetFloat(nm, {"ExposureTime", "ExposureTimeAbs"}, cfg.exposure_us);
        }
        if (cfg.gain_db >= 0) {
            SetEnum(nm, "GainAuto", "Off");
            SetFloat(nm, {"Gain"}, cfg.gain_db);
        }

        // --- Link throughput ---------------------------------------------
        if (cfg.max_throughput) {
            SetEnum(nm, "DeviceLinkThroughputLimitMode", "Off");  // USB3
        }
        if (cfg.gige_packet_size > 0) SetInt(nm, {"GevSCPSPacketSize"}, cfg.gige_packet_size);
        if (cfg.gige_inter_packet_delay >= 0) SetInt(nm, {"GevSCPD"}, cfg.gige_inter_packet_delay);

        // --- Frame rate ----------------------------------------------------
        const bool limit_rate = cfg.frame_rate_hz > 0 && cfg.trigger == TriggerMode::FreeRun;
        SetBool(nm, "AcquisitionFrameRateEnable", limit_rate);
        if (limit_rate) {
            SetFloat(nm, {"AcquisitionFrameRate", "AcquisitionFrameRateAbs"}, cfg.frame_rate_hz);
        }

        // --- Triggering ----------------------------------------------------
        // GigE ace classic also has an AcquisitionStart trigger; keep it off.
        if (SetEnum(nm, "TriggerSelector", "AcquisitionStart")) SetEnum(nm, "TriggerMode", "Off");
        SetEnum(nm, "TriggerSelector", "FrameStart");
        if (cfg.trigger == TriggerMode::FreeRun) {
            SetEnum(nm, "TriggerMode", "Off");
        } else {
            SetEnum(nm, "TriggerMode", "On");
            const std::string src =
                cfg.trigger == TriggerMode::Software ? "Software" : cfg.trigger_line;
            if (!SetEnum(nm, "TriggerSource", src.c_str())) {
                LOG_WARN("camera") << tag << ": trigger source " << src << " rejected";
            }
            if (cfg.trigger == TriggerMode::Hardware) {
                SetEnum(nm, "TriggerActivation", cfg.trigger_activation.c_str());
            }
        }

        // --- Sync output ---------------------------------------------------
        if (!cfg.strobe_line.empty()) {
            SetEnum(nm, "LineSelector", cfg.strobe_line.c_str());
            SetEnum(nm, "LineMode", "Output");
            if (!SetEnum(nm, "LineSource", "ExposureActive")) {
                LOG_WARN("camera") << tag << ": could not route ExposureActive to " << cfg.strobe_line;
            }
        }

        // --- Anything else ----------------------------------------------
        for (const auto& [name, value] : cfg.extra_params) {
            if (!SetParameter(name, value)) {
                LOG_WARN("camera") << tag << ": could not set " << name << "=" << value;
            }
        }

        impl_->camera.MaxNumBuffer.SetValue(cfg.buffer_count);
        impl_->NoteTiming();

        LOG_INFO("camera") << tag << ": " << GetInt(nm, "Width") << "x"
                  << GetInt(nm, "Height") << " @ (" << GetInt(nm, "OffsetX") << ","
                  << GetInt(nm, "OffsetY") << ") bin " << cfg.binning_h << "x" << cfg.binning_v
                  << ", exposure " << GetFloat(nm, {"ExposureTime", "ExposureTimeAbs"})
                  << " us, trigger " << ToString(cfg.trigger) << ", max "
                  << ResultingFrameRate() << " fps";
        return true;
    } catch (const Pylon::GenericException& e) {
        return Fail(std::string("configure failed: ") + e.GetDescription());
    }
}

bool BaslerCamera::Start(FrameCallback callback) {
    if (grab_thread_id_ == std::this_thread::get_id()) return false;
    std::lock_guard<std::recursive_mutex> life(lifecycle_);
    if (!open_ || grabbing_) return false;
    Stop();  // a loop that ended by itself still has to be joined
    std::lock_guard<std::recursive_mutex> lock(device_);
    callback_ = std::move(callback);
    try {
        impl_->camera.StartGrabbing(config_.latest_image_only
                                        ? Pylon::GrabStrategy_LatestImageOnly
                                        : Pylon::GrabStrategy_OneByOne);
    } catch (const Pylon::GenericException& e) {
        return Fail(std::string("start failed: ") + e.GetDescription());
    }
    stop_requested_ = false;
    grabbing_ = true;
    grab_thread_ = std::thread(&BaslerCamera::GrabLoop, this, config_.name, config_.pixel_format);
    return true;
}

void BaslerCamera::Stop() {
    stop_requested_ = true;
    if (grab_thread_id_ == std::this_thread::get_id()) return;  // cannot join itself
    std::lock_guard<std::recursive_mutex> life(lifecycle_);
    stop_requested_ = true;
    if (!grab_thread_.joinable()) return;
    grab_thread_.join();
    std::lock_guard<std::recursive_mutex> lock(device_);
    try {
        if (impl_->camera.IsGrabbing()) impl_->camera.StopGrabbing();
    } catch (const Pylon::GenericException& e) {
        LOG_WARN("camera") << config_.name << ": stop: " << e.GetDescription();
    }
}

// Gets its own copies of the config strings: config_ may change meanwhile.
void BaslerCamera::GrabLoop(std::string name, std::string pixel_format) {
    using clock = std::chrono::steady_clock;
    grab_thread_id_ = std::this_thread::get_id();
    Pylon::CGrabResultPtr result;
    DeviceClock device_clock;
    // Errors can come at frame rate; log at most one a second.
    uint64_t errors = 0;
    clock::time_point last_error_log{};
    auto report = [&](const std::string& what) {
        ++errors;
        const auto now = clock::now();
        if (now - last_error_log < std::chrono::seconds(1)) return;
        last_error_log = now;
        Fail(what + " (" + std::to_string(errors) + " since start)");
    };
    while (!stop_requested_) {
        try {
            if (!impl_->camera.RetrieveResult(100, result, Pylon::TimeoutHandling_Return)) {
                if (impl_->camera.IsCameraDeviceRemoved()) { removed_ = true; break; }
                if (!impl_->camera.IsGrabbing()) { Fail("grabbing ended unexpectedly"); break; }
                continue;
            }
            if (!result->GrabSucceeded()) {
                report("grab error " + std::to_string(result->GetErrorCode()) + ": " +
                       result->GetErrorDescription().c_str());
                continue;
            }

            Frame f;
            f.data = static_cast<const uint8_t*>(result->GetBuffer());
            f.size = result->GetImageSize();
            f.width = static_cast<int>(result->GetWidth());
            f.height = static_cast<int>(result->GetHeight());
            f.offset_x = static_cast<int>(result->GetOffsetX());
            f.offset_y = static_cast<int>(result->GetOffsetY());
            if (!result->GetStride(f.stride)) f.stride = f.height ? f.size / f.height : 0;
            f.pixel_format = pixel_format;
            f.device_timestamp = result->GetTimeStamp();
            // The camera's own counter shows frames lost on the way. pylon's
            // GetImageNumber() only counts what was retrieved: never a gap.
            const uint64_t block = result->GetBlockID();
            f.frame_number = block != UINT64_MAX ? block : static_cast<uint64_t>(result->GetImageNumber());
            f.host_time = std::chrono::steady_clock::now();
            // 1 tick = 1 ns on USB cameras; taken when the exposure starts. The
            // image arrives after exposure and read-out at the earliest.
            const auto us = [](double v) {
                return std::chrono::duration_cast<clock::duration>(std::chrono::duration<double, std::micro>(v));
            };
            const double exposure = impl_->exposure_us;
            f.exposure_time = device_clock.ToHost(std::chrono::nanoseconds(f.device_timestamp), f.host_time,
                                                  us(exposure + impl_->readout_us)) + us(exposure / 2);
            f.camera_name = name;
            // Zero-copy: the pylon buffer goes back to the pool when the
            // last copy of this Frame is dropped.
            f.owner = ledger_.Track(std::make_shared<HeldResult>(HeldResult{impl_->session, result}));
            result.Release();

            if (callback_) callback_(f);
        } catch (const Pylon::GenericException& e) {
            report(std::string("grab loop: ") + e.GetDescription());
            if (impl_->camera.IsCameraDeviceRemoved()) { removed_ = true; break; }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));  // do not spin on a dead device
        }
    }
    result.Release();
    grabbing_ = false;
    grab_thread_id_ = std::thread::id();
}

bool BaslerCamera::SetRoiOffset(int offset_x, int offset_y) {
    std::lock_guard<std::recursive_mutex> lock(device_);
    if (!open_) return false;
    try {
        auto& nm = impl_->camera.GetNodeMap();
        const bool ok = SetInt(nm, {"OffsetX"}, offset_x) & SetInt(nm, {"OffsetY"}, offset_y);
        if (ok) {
            config_.roi.offset_x = static_cast<int>(GetInt(nm, "OffsetX"));
            config_.roi.offset_y = static_cast<int>(GetInt(nm, "OffsetY"));
        }
        return ok;
    } catch (const Pylon::GenericException& e) {
        return Fail(std::string("offset: ") + e.GetDescription());
    }
}

bool BaslerCamera::SetExposure(double exposure_us) {
    std::lock_guard<std::recursive_mutex> lock(device_);
    if (!open_) return false;
    try {
        auto& nm = impl_->camera.GetNodeMap();
        if (!SetFloat(nm, {"ExposureTime", "ExposureTimeAbs"}, exposure_us)) return false;
        config_.exposure_us = exposure_us;
        impl_->NoteTiming();
        return true;
    } catch (const Pylon::GenericException& e) {
        return Fail(std::string("exposure: ") + e.GetDescription());
    }
}

bool BaslerCamera::SetGain(double gain_db) {
    std::lock_guard<std::recursive_mutex> lock(device_);
    if (!open_) return false;
    try {
        auto& nm = impl_->camera.GetNodeMap();
        SetEnum(nm, "GainAuto", "Off");
        if (!SetFloat(nm, {"Gain"}, gain_db)) return false;
        config_.gain_db = gain_db;
        return true;
    } catch (const Pylon::GenericException& e) {
        return Fail(std::string("gain: ") + e.GetDescription());
    }
}

CameraReadings BaslerCamera::Readings() const {
    std::lock_guard<std::recursive_mutex> lock(device_);
    CameraReadings r;
    if (!open_) return r;
    try {
        auto& nm = impl_->camera.GetNodeMap();
        impl_->NoteTiming();   // auto exposure
        r.exposure_us = impl_->exposure_us;
        r.gain_db = GetFloat(nm, {"Gain"});
        r.max_fps = GetFloat(nm, {"ResultingFrameRate", "ResultingFrameRateAbs"});
    } catch (const Pylon::GenericException&) {  // e.g. just unplugged
    }
    return r;
}

bool BaslerCamera::SoftwareTrigger() {
    std::lock_guard<std::recursive_mutex> lock(device_);
    if (!open_ || !grabbing_) return false;
    try {
        if (!impl_->camera.WaitForFrameTriggerReady(100, Pylon::TimeoutHandling_Return)) {
            return false;
        }
        impl_->camera.ExecuteSoftwareTrigger();
        return true;
    } catch (const Pylon::GenericException& e) {
        return Fail(std::string("trigger: ") + e.GetDescription());
    }
}

CameraInfo BaslerCamera::info() const {
    std::lock_guard<std::recursive_mutex> lock(device_);
    if (!open_) return {};
    return ToInfo(impl_->camera.GetDeviceInfo());
}

double BaslerCamera::ResultingFrameRate() const {
    std::lock_guard<std::recursive_mutex> lock(device_);
    if (!open_) return 0.0;
    try {
        return GetFloat(impl_->camera.GetNodeMap(), {"ResultingFrameRate", "ResultingFrameRateAbs"});
    } catch (const Pylon::GenericException&) {
        return 0.0;
    }
}

int BaslerCamera::SensorWidth() const {
    std::lock_guard<std::recursive_mutex> lock(device_);
    if (!open_) return 0;
    try {
        return static_cast<int>(Pylon::CIntegerParameter(impl_->camera.GetNodeMap(), "WidthMax").GetValueOrDefault(0));
    } catch (const Pylon::GenericException&) { return 0; }
}

int BaslerCamera::SensorHeight() const {
    std::lock_guard<std::recursive_mutex> lock(device_);
    if (!open_) return 0;
    try {
        return static_cast<int>(Pylon::CIntegerParameter(impl_->camera.GetNodeMap(), "HeightMax").GetValueOrDefault(0));
    } catch (const Pylon::GenericException&) { return 0; }
}

bool BaslerCamera::SetParameter(const std::string& name, const std::string& value) {
    std::lock_guard<std::recursive_mutex> lock(device_);
    if (!open_) return false;
    try {
        Pylon::CParameter p(impl_->camera.GetNodeMap(), name.c_str());
        if (!p.IsWritable()) return false;
        p.FromString(value.c_str());
        return true;
    } catch (const Pylon::GenericException& e) {
        return Fail(name + ": " + e.GetDescription());
    }
}

std::string BaslerCamera::GetParameter(const std::string& name) const {
    std::lock_guard<std::recursive_mutex> lock(device_);
    if (!open_) return {};
    try {
        Pylon::CParameter p(impl_->camera.GetNodeMap(), name.c_str());
        return p.IsReadable() ? std::string(p.ToString().c_str()) : std::string();
    } catch (const Pylon::GenericException&) {
        return {};
    }
}

#else
// =====================================================================
// Stub: built without the pylon SDK.
// =====================================================================

PylonSession::PylonSession() {}
PylonSession::~PylonSession() {}

struct BaslerCamera::Impl {};

bool BaslerCamera::Available() { return false; }
std::vector<CameraInfo> BaslerCamera::ListDevices(bool) { return {}; }

BaslerCamera::BaslerCamera(CameraConfig config)
    : impl_(std::make_unique<Impl>()), config_(std::move(config)) {}
BaslerCamera::~BaslerCamera() = default;

bool BaslerCamera::Fail(const std::string& what) const {
    LOG_WARN("camera") << what;
    last_error_ = what;
    return false;
}
bool BaslerCamera::Open() { return Fail("built without the pylon SDK"); }
void BaslerCamera::Close() {}
bool BaslerCamera::IsRemoved() const { return false; }
std::string BaslerCamera::last_error() const { return last_error_; }
CameraConfig BaslerCamera::config() const { return config_; }
CameraLimits BaslerCamera::limits() const { return {}; }
CameraReadings BaslerCamera::Readings() const { return {}; }
bool BaslerCamera::Configure(const CameraConfig& c) { config_ = c; return false; }
bool BaslerCamera::Start(FrameCallback) { return false; }
void BaslerCamera::Stop() {}
void BaslerCamera::GrabLoop(std::string, std::string) {}
bool BaslerCamera::SetRoiOffset(int, int) { return false; }
bool BaslerCamera::SetExposure(double) { return false; }
bool BaslerCamera::SetGain(double) { return false; }
bool BaslerCamera::SoftwareTrigger() { return false; }
CameraInfo BaslerCamera::info() const { return {}; }
double BaslerCamera::ResultingFrameRate() const { return 0.0; }
int BaslerCamera::SensorWidth() const { return 0; }
int BaslerCamera::SensorHeight() const { return 0; }
bool BaslerCamera::SetParameter(const std::string&, const std::string&) { return false; }
std::string BaslerCamera::GetParameter(const std::string&) const { return {}; }

#endif

}  // namespace turret::camera
