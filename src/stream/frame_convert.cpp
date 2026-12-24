#include "turret/stream/frame_convert.h"

#include <opencv2/imgproc.hpp>

namespace turret::stream {

namespace {

bool StartsWith(const std::string& s, const char* prefix) {
    return s.rfind(prefix, 0) == 0;
}

// Significant bits of an unpacked 16-bit mono format, e.g. Mono12 -> 12.
int MonoBits(const std::string& pf) {
    if (pf == "Mono10") return 10;
    if (pf == "Mono12") return 12;
    if (pf == "Mono16") return 16;
    return 0;
}

}  // namespace

cv::Mat FrameToMat(const camera::Frame& f) {
    if (!f.valid() || f.width <= 0 || f.height <= 0) return {};
    const std::string& pf = f.pixel_format;
    const size_t step = f.stride ? f.stride : static_cast<size_t>(cv::Mat::AUTO_STEP);
    void* data = const_cast<uint8_t*>(f.data);

    int type = -1;
    if (pf == "Mono8" || (StartsWith(pf, "Bayer") && pf.size() >= 8 && pf.compare(pf.size() - 1, 1, "8") == 0)) {
        type = CV_8UC1;
    } else if (MonoBits(pf) > 0) {
        type = CV_16UC1;
    } else if (pf == "RGB8" || pf == "BGR8" || pf == "RGB8Packed" || pf == "BGR8Packed") {
        type = CV_8UC3;
    }
    if (type < 0) return {};

    cv::Mat m(f.height, f.width, type, data, step);
    // Guard against a buffer smaller than the claimed geometry.
    const size_t needed = m.step[0] * static_cast<size_t>(f.height - 1) +
                          static_cast<size_t>(f.width) * m.elemSize();
    if (needed > f.size) return {};
    return m;
}

cv::Mat FrameToDisplay(const camera::Frame& f) {
    const cv::Mat raw = FrameToMat(f);
    if (raw.empty()) return {};
    const std::string& pf = f.pixel_format;

    cv::Mat out;
    if (raw.type() == CV_16UC1) {
        // e.g. Mono12 -> keep the top 8 of 12 bits.
        raw.convertTo(out, CV_8UC1, 1.0 / (1 << (MonoBits(pf) - 8)));
    } else if (StartsWith(pf, "Bayer")) {
        // GenICam names the pattern from pixel (0,0); OpenCV from (1,1).
        int code = cv::COLOR_BayerBG2BGR;                       // BayerRG8
        if (StartsWith(pf, "BayerBG")) code = cv::COLOR_BayerRG2BGR;
        else if (StartsWith(pf, "BayerGR")) code = cv::COLOR_BayerGB2BGR;
        else if (StartsWith(pf, "BayerGB")) code = cv::COLOR_BayerGR2BGR;
        cv::cvtColor(raw, out, code);
    } else if (StartsWith(pf, "RGB8")) {
        cv::cvtColor(raw, out, cv::COLOR_RGB2BGR);
    } else {
        out = raw.clone();  // Mono8 / BGR8
    }
    return out;
}

}  // namespace turret::stream
