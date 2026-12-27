#pragma once
// Turns camera frames into JPEGs for the browser, once per image however many
// people watch, and only while somebody does.

#include <condition_variable>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include "turret/camera/camera_service.h"
#include "turret/camera/camera.h"

namespace turret::stream {

class VideoEncoder : public camera::VideoFeed {
public:
    // on_demand(i, watched): first viewer of cameras[i] came / last one left.
    // Called under a lock: must be quick and not call back.
    VideoEncoder(std::vector<std::string> cameras, int max_width, int jpeg_quality,
                 std::function<void(size_t, bool)> on_demand);

    // What to send along with a picture, asked once it is encoded so that it is
    // as fresh as can be. Set before the first Encode().
    using Note = std::function<std::string(const std::string& camera, const camera::Frame&)>;
    void SetNote(Note note) { note_ = std::move(note); }

    // Unknown camera names are ignored by all three (WaitNext still waits, so
    // a caller polling in a loop does not spin).
    void AddViewer(const std::string& camera) override;
    void RemoveViewer(const std::string& camera) override;
    bool WaitNext(const std::string& camera, uint64_t after_seq, int timeout_ms, camera::Jpeg* out) override;

    // Encode a frame of cameras[i]. One thread per camera.
    void Encode(size_t i, const camera::Frame& frame);
    // Forget the last images, so nobody is shown an old one as if it were live.
    void Clear();
    void Stop();  // wakes all waiting viewers

    uint64_t encoded() const;

private:
    struct Channel {
        std::string name;
        int viewers = 0;
        camera::Jpeg latest;   // data empty = none; seq never goes back
    };
    Channel* Find(const std::string& name);

    const int max_width_, quality_;
    const std::function<void(size_t, bool)> on_demand_;
    Note note_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::vector<Channel> channels_;
    uint64_t encoded_ = 0;
    bool stopping_ = false;
};

}  // namespace turret::stream
