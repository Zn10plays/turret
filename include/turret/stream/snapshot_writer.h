#pragma once
// Saves full-resolution snapshots as PNG on a background thread.
//
// Save() copies the pixels right away (so no camera buffer is held) and
// returns; the PNG is written by a worker thread so neither the camera thread
// nor the control loop waits on the SD card.
//
// Files: <dir>/<YYYYmmdd-HHMMSS-mmm>_<camera>_f<frame number>.png
// Pixels are stored as the camera sent them (Mono8 -> 8-bit gray, Mono12 ->
// 16-bit PNG, Bayer -> raw mosaic), i.e. lossless and unprocessed.

#include <condition_variable>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>

#include "turret/camera/camera.h"

namespace turret::stream {

class SnapshotWriter {
public:
    explicit SnapshotWriter(std::string directory);
    ~SnapshotWriter();  // finishes pending writes

    // Queue one snapshot of these frames (e.g. both halves of a stereo pair,
    // which then share a timestamp). Returns false if a frame can't be saved.
    bool Save(const std::vector<camera::Frame>& frames);

    // Path of the last file written (empty if none yet).
    std::string last_path() const;
    const std::string& directory() const { return dir_; }

private:
    struct Job {
        std::string path;
        cv::Mat image;
    };
    void Worker();

    std::string dir_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<Job> jobs_;
    std::string last_path_;
    bool stopping_ = false;
    std::thread worker_;
};

}  // namespace turret::stream
