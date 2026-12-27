#include "turret/stream/video_encoder.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "turret/stream/frame_convert.h"

namespace turret::stream {

VideoEncoder::VideoEncoder(std::vector<std::string> cameras, int max_width, int jpeg_quality,
                           std::function<void(size_t, bool)> on_demand)
    : max_width_(max_width), quality_(jpeg_quality), on_demand_(std::move(on_demand)) {
    for (auto& name : cameras) {
        Channel c;
        c.name = std::move(name);
        channels_.push_back(std::move(c));
    }
}

VideoEncoder::Channel* VideoEncoder::Find(const std::string& name) {
    for (auto& c : channels_) if (c.name == name) return &c;
    return nullptr;
}

void VideoEncoder::AddViewer(const std::string& camera) {
    std::lock_guard<std::mutex> lock(mutex_);
    Channel* c = Find(camera);
    if (c && ++c->viewers == 1 && on_demand_) on_demand_(static_cast<size_t>(c - channels_.data()), true);
}

void VideoEncoder::RemoveViewer(const std::string& camera) {
    std::lock_guard<std::mutex> lock(mutex_);
    Channel* c = Find(camera);
    if (!c || c->viewers == 0 || --c->viewers > 0) return;
    c->latest.data.reset();
    if (on_demand_) on_demand_(static_cast<size_t>(c - channels_.data()), false);
}

bool VideoEncoder::WaitNext(const std::string& camera, uint64_t after_seq, int timeout_ms, camera::Jpeg* out) {
    std::unique_lock<std::mutex> lock(mutex_);
    const Channel* c = Find(camera);
    auto ready = [&] { return c && c->latest.data && c->latest.seq > after_seq; };
    cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), [&] { return stopping_ || ready(); });
    if (stopping_ || !ready()) return false;
    *out = c->latest;
    return true;
}

void VideoEncoder::Encode(size_t i, const camera::Frame& frame) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopping_ || channels_[i].viewers == 0) return;
    }
    // 8-bit gray needs no conversion, so work on the driver's buffer directly.
    cv::Mat img = frame.pixel_format == "Mono8" ? FrameToMat(frame) : FrameToDisplay(frame);
    if (img.empty()) return;
    if (max_width_ > 0 && img.cols > max_width_) {
        const double s = static_cast<double>(max_width_) / img.cols;
        cv::Mat small;
        cv::resize(img, small, cv::Size(), s, s, cv::INTER_AREA);
        img = small;
    }
    auto bytes = std::make_shared<std::vector<unsigned char>>();
    if (!cv::imencode(".jpg", img, *bytes, {cv::IMWRITE_JPEG_QUALITY, quality_})) return;
    std::string note = note_ ? note_(channels_[i].name, frame) : "";   // the name never changes
    {
        std::lock_guard<std::mutex> lock(mutex_);
        ++encoded_;
        Channel& c = channels_[i];
        if (c.viewers == 0) return;  // left meanwhile; keep no old image
        c.latest.data = std::move(bytes);
        c.latest.note = std::move(note);
        ++c.latest.seq;
    }
    cv_.notify_all();
}

void VideoEncoder::Clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& c : channels_) c.latest.data.reset();
}

void VideoEncoder::Stop() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
    }
    cv_.notify_all();
}

uint64_t VideoEncoder::encoded() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return encoded_;
}

}  // namespace turret::stream
