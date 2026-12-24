#pragma once
// Saves full-resolution snapshots as PNG on a background thread.
//
// Save() copies the pixels right away (so no camera buffer is held) and
// returns; the PNG is written by a worker thread so neither the camera thread
// nor the control loop waits on the SD card.
//
// Files: <dir>/<YYYYmmdd-HHMMSS-mmm>_<camera>_f<frame number>.png
// Pixels are stored as the camera sent them (Mono8 -> 8-bit gray, Mono12 ->
// 16-bit PNG, Bayer -> raw mosaic), i.e. lossless and unprocessed. A file
// appears under its final name only once it is complete.

#include <condition_variable>
#include <cstddef>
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
    // Refuses to save when the disk would have less than min_free_mb left, or
    // while max_queue images are still waiting to be written.
    explicit SnapshotWriter(std::string directory, int min_free_mb = 0, size_t max_queue = 4);
    ~SnapshotWriter();  // finishes pending writes

    // Queue one snapshot of these frames (e.g. both halves of a stereo pair,
    // which then share a timestamp). Returns false if they can't be saved.
    bool Save(const std::vector<camera::Frame>& frames, std::string* error = nullptr);
    // Is there disk space for one more?
    bool HasSpace(std::string* error) const;

    // Path of the last file written (empty if none yet).
    std::string last_path() const;
    const std::string& directory() const { return dir_; }

private:
    struct Job {
        std::string path;
        cv::Mat image;
    };
    void Worker();

    bool Write(const Job& job);

    const std::string dir_;
    const int min_free_mb_;
    const size_t max_queue_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<Job> jobs_;
    bool writing_ = false;
    std::string last_path_;
    bool stopping_ = false;
    std::thread worker_;
};

}  // namespace turret::stream
