#include "turret/camera/basler_camera.h"

#include <iostream>

#ifdef TURRET_HAVE_PYLON
#include <mutex>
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

struct PylonScope {
    PylonScope() { PylonRuntime::Acquire(); }
    ~PylonScope() { PylonRuntime::Release(); }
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

CameraInfo ToInfo(const Pylon::CDeviceInfo& d) {
    CameraInfo i;
    i.serial = d.GetSerialNumber().c_str();
    i.model = d.GetModelName().c_str();
    i.vendor = d.GetVendorName().c_str();
    i.device_class = d.GetDeviceClass().c_str();
    i.user_name = d.GetUserDefinedName().c_str();
    return i;
}

}  // namespace

struct BaslerCamera::Impl {
    PylonScope runtime;  // must be constructed before / destroyed after camera
    Pylon::CBaslerUniversalInstantCamera camera;
};

bool BaslerCamera::Available() { return true; }

std::vector<CameraInfo> BaslerCamera::ListDevices() {
    PylonScope runtime;
    std::vector<CameraInfo> out;
    try {
        Pylon::DeviceInfoList_t devices;
        Pylon::CTlFactory::GetInstance().EnumerateDevices(devices);
        for (const auto& d : devices) out.push_back(ToInfo(d));
    } catch (const Pylon::GenericException& e) {
        std::cerr << "[Basler] enumerate failed: " << e.GetDescription() << "\n";
    }
    return out;
}

BaslerCamera::BaslerCamera(CameraConfig config)
    : impl_(std::make_unique<Impl>()), config_(std::move(config)) {}

BaslerCamera::~BaslerCamera() { Close(); }

bool BaslerCamera::Open() {
    if (IsOpen()) return true;
    try {
        auto& factory = Pylon::CTlFactory::GetInstance();
        Pylon::DeviceInfoList_t devices;
        factory.EnumerateDevices(devices);

        const Pylon::CDeviceInfo* chosen = nullptr;
        if (!config_.serial.empty()) {
            for (const auto& d : devices) {
                if (config_.serial == d.GetSerialNumber().c_str()) { chosen = &d; break; }
            }
        } else if (config_.device_index >= 0 &&
                   config_.device_index < static_cast<int>(devices.size())) {
            chosen = &devices[config_.device_index];
        }
        if (!chosen) {
            std::cerr << "[Basler:" << config_.name << "] camera not found (serial='"
                      << config_.serial << "', index " << config_.device_index
                      << ", " << devices.size() << " device(s) present)\n";
            return false;
        }

        impl_->camera.Attach(factory.CreateDevice(*chosen));
        impl_->camera.Open();
        const auto i = info();
        std::cout << "[Basler:" << config_.name << "] opened " << i.model << " s/n "
                  << i.serial << " (" << i.device_class << ")\n";
        return true;
    } catch (const Pylon::GenericException& e) {
        std::cerr << "[Basler:" << config_.name << "] open failed: " << e.GetDescription() << "\n";
        return false;
    }
}

void BaslerCamera::Close() {
    Stop();
    try {
        if (impl_->camera.IsPylonDeviceAttached()) {
            if (impl_->camera.IsOpen()) impl_->camera.Close();
            impl_->camera.DestroyDevice();
        }
    } catch (const Pylon::GenericException& e) {
        std::cerr << "[Basler:" << config_.name << "] close: " << e.GetDescription() << "\n";
    }
}

bool BaslerCamera::IsOpen() const {
    return impl_->camera.IsPylonDeviceAttached() && impl_->camera.IsOpen();
}

bool BaslerCamera::Configure(const CameraConfig& cfg) {
    if (!IsOpen()) {
        std::cerr << "[Basler:" << cfg.name << "] Configure: camera not open\n";
        return false;
    }
    if (IsGrabbing()) {
        std::cerr << "[Basler:" << cfg.name << "] Configure: stop grabbing first\n";
        return false;
    }

    config_ = cfg;
    const char* tag = config_.name.c_str();
    try {
        auto& nm = impl_->camera.GetNodeMap();

        // --- Format -----------------------------------------------------
        if (!SetEnum(nm, "PixelFormat", cfg.pixel_format.c_str())) {
            std::cerr << "[Basler:" << tag << "] pixel format " << cfg.pixel_format
                      << " not supported, keeping current\n";
        }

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
                std::cerr << "[Basler:" << tag << "] trigger source " << src << " rejected\n";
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
                std::cerr << "[Basler:" << tag << "] could not route ExposureActive to "
                          << cfg.strobe_line << "\n";
            }
        }

        // --- Anything else ----------------------------------------------
        for (const auto& [name, value] : cfg.extra_params) {
            if (!SetParameter(name, value)) {
                std::cerr << "[Basler:" << tag << "] could not set " << name << "=" << value << "\n";
            }
        }

        impl_->camera.MaxNumBuffer.SetValue(cfg.buffer_count);

        std::cout << "[Basler:" << tag << "] " << GetInt(nm, "Width") << "x"
                  << GetInt(nm, "Height") << " @ (" << GetInt(nm, "OffsetX") << ","
                  << GetInt(nm, "OffsetY") << ") bin " << cfg.binning_h << "x" << cfg.binning_v
                  << ", exposure " << GetFloat(nm, {"ExposureTime", "ExposureTimeAbs"})
                  << " us, trigger " << ToString(cfg.trigger) << ", max "
                  << ResultingFrameRate() << " fps\n";
        return true;
    } catch (const Pylon::GenericException& e) {
        std::cerr << "[Basler:" << tag << "] configure failed: " << e.GetDescription() << "\n";
        return false;
    }
}

bool BaslerCamera::Start(FrameCallback callback) {
    if (!IsOpen() || IsGrabbing()) return false;
    callback_ = std::move(callback);
    try {
        impl_->camera.StartGrabbing(config_.latest_image_only
                                        ? Pylon::GrabStrategy_LatestImageOnly
                                        : Pylon::GrabStrategy_OneByOne);
    } catch (const Pylon::GenericException& e) {
        std::cerr << "[Basler:" << config_.name << "] start failed: " << e.GetDescription() << "\n";
        return false;
    }
    grabbing_ = true;
    grab_thread_ = std::thread(&BaslerCamera::GrabLoop, this);
    return true;
}

void BaslerCamera::Stop() {
    grabbing_ = false;
    if (grab_thread_.joinable()) {
        if (grab_thread_.get_id() == std::this_thread::get_id()) grab_thread_.detach();
        else grab_thread_.join();
    }
    try {
        if (impl_->camera.IsGrabbing()) impl_->camera.StopGrabbing();
    } catch (const Pylon::GenericException& e) {
        std::cerr << "[Basler:" << config_.name << "] stop: " << e.GetDescription() << "\n";
    }
}

void BaslerCamera::GrabLoop() {
    Pylon::CGrabResultPtr result;
    while (grabbing_) {
        try {
            if (!impl_->camera.RetrieveResult(100, result, Pylon::TimeoutHandling_Return)) {
                if (impl_->camera.IsCameraDeviceRemoved()) {
                    std::cerr << "[Basler:" << config_.name << "] camera removed\n";
                    grabbing_ = false;
                }
                continue;
            }
            if (!result->GrabSucceeded()) {
                std::cerr << "[Basler:" << config_.name << "] grab error "
                          << result->GetErrorCode() << ": "
                          << result->GetErrorDescription() << "\n";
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
            f.pixel_format = config_.pixel_format;
            f.device_timestamp = result->GetTimeStamp();
            f.frame_number = static_cast<uint64_t>(result->GetImageNumber());
            f.host_time = std::chrono::steady_clock::now();
            f.camera_name = config_.name;
            // Zero-copy: the pylon buffer goes back to the pool when the
            // last copy of this Frame is dropped.
            f.owner = std::make_shared<Pylon::CGrabResultPtr>(result);
            result.Release();

            if (callback_) callback_(f);
        } catch (const Pylon::GenericException& e) {
            std::cerr << "[Basler:" << config_.name << "] grab loop: " << e.GetDescription() << "\n";
            if (impl_->camera.IsCameraDeviceRemoved()) grabbing_ = false;
        }
    }
}

bool BaslerCamera::SetRoiOffset(int offset_x, int offset_y) {
    if (!IsOpen()) return false;
    try {
        auto& nm = impl_->camera.GetNodeMap();
        const bool ok = SetInt(nm, {"OffsetX"}, offset_x) & SetInt(nm, {"OffsetY"}, offset_y);
        if (ok) {
            config_.roi.offset_x = static_cast<int>(GetInt(nm, "OffsetX"));
            config_.roi.offset_y = static_cast<int>(GetInt(nm, "OffsetY"));
        }
        return ok;
    } catch (const Pylon::GenericException& e) {
        std::cerr << "[Basler:" << config_.name << "] offset: " << e.GetDescription() << "\n";
        return false;
    }
}

bool BaslerCamera::SetExposure(double exposure_us) {
    if (!IsOpen()) return false;
    try {
        auto& nm = impl_->camera.GetNodeMap();
        if (!SetFloat(nm, {"ExposureTime", "ExposureTimeAbs"}, exposure_us)) return false;
        config_.exposure_us = exposure_us;
        return true;
    } catch (const Pylon::GenericException& e) {
        std::cerr << "[Basler:" << config_.name << "] exposure: " << e.GetDescription() << "\n";
        return false;
    }
}

bool BaslerCamera::SoftwareTrigger() {
    if (!IsGrabbing()) return false;
    try {
        if (!impl_->camera.WaitForFrameTriggerReady(100, Pylon::TimeoutHandling_Return)) {
            return false;
        }
        impl_->camera.ExecuteSoftwareTrigger();
        return true;
    } catch (const Pylon::GenericException& e) {
        std::cerr << "[Basler:" << config_.name << "] trigger: " << e.GetDescription() << "\n";
        return false;
    }
}

CameraInfo BaslerCamera::info() const {
    if (!impl_->camera.IsPylonDeviceAttached()) return {};
    return ToInfo(impl_->camera.GetDeviceInfo());
}

double BaslerCamera::ResultingFrameRate() const {
    if (!IsOpen()) return 0.0;
    try {
        return GetFloat(impl_->camera.GetNodeMap(), {"ResultingFrameRate", "ResultingFrameRateAbs"});
    } catch (const Pylon::GenericException&) {
        return 0.0;
    }
}

int BaslerCamera::SensorWidth() const {
    if (!IsOpen()) return 0;
    try {
        return static_cast<int>(Pylon::CIntegerParameter(impl_->camera.GetNodeMap(), "WidthMax").GetValueOrDefault(0));
    } catch (const Pylon::GenericException&) { return 0; }
}

int BaslerCamera::SensorHeight() const {
    if (!IsOpen()) return 0;
    try {
        return static_cast<int>(Pylon::CIntegerParameter(impl_->camera.GetNodeMap(), "HeightMax").GetValueOrDefault(0));
    } catch (const Pylon::GenericException&) { return 0; }
}

bool BaslerCamera::SetParameter(const std::string& name, const std::string& value) {
    if (!IsOpen()) return false;
    try {
        Pylon::CParameter p(impl_->camera.GetNodeMap(), name.c_str());
        if (!p.IsWritable()) return false;
        p.FromString(value.c_str());
        return true;
    } catch (const Pylon::GenericException& e) {
        std::cerr << "[Basler:" << config_.name << "] " << name << ": " << e.GetDescription() << "\n";
        return false;
    }
}

std::string BaslerCamera::GetParameter(const std::string& name) const {
    if (!IsOpen()) return {};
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

namespace {
bool Unavailable(const std::string& name) {
    std::cerr << "[Basler:" << name << "] built without pylon SDK - install pylon "
              << "and re-run cmake to enable Basler cameras\n";
    return false;
}
}  // namespace

struct BaslerCamera::Impl {};

bool BaslerCamera::Available() { return false; }
std::vector<CameraInfo> BaslerCamera::ListDevices() { return {}; }

BaslerCamera::BaslerCamera(CameraConfig config)
    : impl_(std::make_unique<Impl>()), config_(std::move(config)) {}
BaslerCamera::~BaslerCamera() = default;

bool BaslerCamera::Open() { return Unavailable(config_.name); }
void BaslerCamera::Close() {}
bool BaslerCamera::IsOpen() const { return false; }
bool BaslerCamera::Configure(const CameraConfig& c) { config_ = c; return Unavailable(c.name); }
bool BaslerCamera::Start(FrameCallback) { return Unavailable(config_.name); }
void BaslerCamera::Stop() {}
void BaslerCamera::GrabLoop() {}
bool BaslerCamera::SetRoiOffset(int, int) { return false; }
bool BaslerCamera::SetExposure(double) { return false; }
bool BaslerCamera::SoftwareTrigger() { return false; }
CameraInfo BaslerCamera::info() const { return {}; }
double BaslerCamera::ResultingFrameRate() const { return 0.0; }
int BaslerCamera::SensorWidth() const { return 0; }
int BaslerCamera::SensorHeight() const { return 0; }
bool BaslerCamera::SetParameter(const std::string&, const std::string&) { return false; }
std::string BaslerCamera::GetParameter(const std::string&) const { return {}; }

#endif

}  // namespace turret::camera
