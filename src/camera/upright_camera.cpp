#include "turret/camera/upright_camera.h"

#include <algorithm>

#include <opencv2/core.hpp>

namespace turret::camera {

// Buffers to be used again: a new one of 2 MB costs more than turning it.
struct UprightCamera::Pool : std::enable_shared_from_this<UprightCamera::Pool> {
    using Buffer = std::vector<uint8_t>;
    static constexpr size_t kKeep = 8;

    std::shared_ptr<Buffer> Get(size_t size) {
        std::unique_ptr<Buffer> b;
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (!free.empty()) {
                b = std::move(free.back());
                free.pop_back();
            }
        }
        if (!b) b = std::make_unique<Buffer>();
        b->resize(size);
        return {b.release(), [self = shared_from_this()](Buffer* p) {
                    std::unique_ptr<Buffer> back(p);
                    std::lock_guard<std::mutex> lock(self->mutex);
                    if (self->free.size() < kKeep) self->free.push_back(std::move(back));
                }};
    }

    std::mutex mutex;
    std::vector<std::unique_ptr<Buffer>> free;
};

Roi TurnRoi(const Roi& r, int sensor_width, int sensor_height) {
    return {r.width, r.height, std::max(sensor_width - r.width - r.offset_x, 0),
            std::max(sensor_height - r.height - r.offset_y, 0)};
}

int BytesPerPixel(const std::string& f) {
    if (f == "Mono10" || f == "Mono12" || f == "Mono16") return 2;
    if (f.rfind("RGB8", 0) == 0 || f.rfind("BGR8", 0) == 0) return 3;
    return !f.empty() && f.back() == '8' ? 1 : 0;   // Mono8, BayerRG8, ...
}

UprightCamera::UprightCamera(std::unique_ptr<Camera> inner)
    : inner_(std::move(inner)), pool_(std::make_shared<Pool>()) {}

UprightCamera::~UprightCamera() { inner_->Stop(); }

std::string UprightCamera::last_error() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return error_.empty() ? inner_->last_error() : error_;
}

bool UprightCamera::Configure(const CameraConfig& wanted) {
    CameraConfig c = wanted;
    const CameraLimits l = inner_->limits();
    const bool impossible = c.upside_down && BytesPerPixel(c.pixel_format) == 0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        error_ = impossible ? "pictures in the format " + c.pixel_format + " cannot be turned: use Mono8 or Mono12" : "";
    }
    if (impossible) return false;
    turned_ = c.upside_down;
    sensor_width_ = l.width_max;
    sensor_height_ = l.height_max;
    if (c.upside_down && l.width_max > 0) c.roi = TurnRoi(FitRoi(c.roi, l), l.width_max, l.height_max);
    return inner_->Configure(c);
}

CameraConfig UprightCamera::config() const {
    CameraConfig c = inner_->config();
    const CameraLimits l = inner_->limits();
    c.upside_down = turned_;
    if (turned_ && l.width_max > 0) c.roi = TurnRoi(FitRoi(c.roi, l), l.width_max, l.height_max);
    return c;
}

bool UprightCamera::Start(FrameCallback callback) {
    callback_ = callback;
    if (!turned_) return inner_->Start(std::move(callback));
    return inner_->Start([this, callback = std::move(callback)](const Frame& f) { callback(Turn(f)); });
}

bool UprightCamera::SetRoiOffset(int x, int y) {
    if (!turned_) return inner_->SetRoiOffset(x, y);
    const CameraLimits l = inner_->limits();
    Roi r = inner_->config().roi;
    r.offset_x = x;
    r.offset_y = y;
    r = TurnRoi(FitRoi(r, l), l.width_max, l.height_max);
    return inner_->SetRoiOffset(r.offset_x, r.offset_y);
}

Frame UprightCamera::Turn(const Frame& f) const {
    Frame out = f;
    const Roi r = TurnRoi({f.width, f.height, f.offset_x, f.offset_y}, sensor_width_, sensor_height_);
    out.offset_x = r.offset_x;
    out.offset_y = r.offset_y;
    const int bytes = BytesPerPixel(f.pixel_format);
    const size_t row = static_cast<size_t>(f.width) * bytes;
    const size_t stride = f.stride ? f.stride : row;
    if (!f.valid() || f.width <= 0 || f.height <= 0 || bytes == 0 || stride * (f.height - 1) + row > f.size) {
        // Never pass on a picture that contradicts its position.
        out.data = nullptr;
        out.size = 0;
        out.owner.reset();
        return out;
    }
    auto buffer = pool_->Get(row * f.height);
    const cv::Mat from(f.height, f.width, CV_8UC(bytes), const_cast<uint8_t*>(f.data), stride);
    cv::Mat to(f.height, f.width, CV_8UC(bytes), buffer->data(), row);
    cv::flip(from, to, -1);
    out.data = buffer->data();
    out.size = buffer->size();
    out.stride = row;
    out.owner = std::move(buffer);
    return out;
}

}  // namespace turret::camera
