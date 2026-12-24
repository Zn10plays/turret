#pragma once
// Frame <-> OpenCV helpers shared by the browser video and snapshots.

#include <opencv2/core.hpp>

#include "turret/camera/camera.h"

namespace turret::stream {

// Wrap a Frame's pixels as a cv::Mat WITHOUT copying (the Mat is only valid
// while the Frame is alive - clone() it to keep it). Native layout:
//   Mono8 / Bayer**8      -> CV_8UC1
//   Mono10/12/16 (16-bit) -> CV_16UC1
//   RGB8 / BGR8           -> CV_8UC3
// Returns an empty Mat for formats it does not know (e.g. packed Mono12p).
cv::Mat FrameToMat(const camera::Frame& frame);

// 8-bit gray or BGR image suitable for display / JPEG (debayered, 16-bit
// scaled down). Always a new buffer, safe to keep. Empty if unsupported.
cv::Mat FrameToDisplay(const camera::Frame& frame);

}  // namespace turret::stream
