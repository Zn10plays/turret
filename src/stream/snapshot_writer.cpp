#include "turret/stream/snapshot_writer.h"

#include <chrono>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>

#include <opencv2/imgcodecs.hpp>
#include <unistd.h>

#include "turret/core/log.h"
#include "turret/stream/frame_convert.h"

namespace turret::stream {

namespace {

// When run with sudo, give files back to the real user.
void GiveToSudoUser(const std::string& path) {
    const char* uid = std::getenv("SUDO_UID");
    const char* gid = std::getenv("SUDO_GID");
    if (uid && gid && ::chown(path.c_str(), std::atoi(uid), std::atoi(gid)) != 0) {
        // not fatal
    }
}

std::string Timestamp() {
    using namespace std::chrono;
    const auto now = system_clock::now();
    const std::time_t t = system_clock::to_time_t(now);
    const int ms = static_cast<int>(duration_cast<milliseconds>(now.time_since_epoch()).count() % 1000);
    std::tm tm{};
    localtime_r(&t, &tm);
    std::ostringstream os;
    os << std::put_time(&tm, "%Y%m%d-%H%M%S") << "-" << std::setw(3) << std::setfill('0') << ms;
    return os.str();
}

}  // namespace

SnapshotWriter::SnapshotWriter(std::string directory, int min_free_mb, size_t max_queue)
    : dir_(std::move(directory)), min_free_mb_(min_free_mb), max_queue_(max_queue),
      worker_(&SnapshotWriter::Worker, this) {}

SnapshotWriter::~SnapshotWriter() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
    }
    cv_.notify_all();
    worker_.join();
}

bool SnapshotWriter::HasSpace(std::string* error) const {
    namespace fs = std::filesystem;
    // The folder may not exist yet: ask about the nearest one that does.
    fs::path p = fs::absolute(dir_).lexically_normal();
    std::error_code ec;
    while (!fs::exists(p, ec) && p.has_relative_path()) p = p.parent_path();
    const auto space = fs::space(p, ec);
    if (ec) {
        if (error) *error = "cannot check the free disk space: " + ec.message();
        return false;
    }
    const auto free_mb = space.available / (1024 * 1024);
    if (free_mb >= static_cast<uintmax_t>(min_free_mb_)) return true;
    if (error) {
        *error = "disk almost full: " + std::to_string(free_mb) + " MB free, snapshots need " +
                 std::to_string(min_free_mb_) + " MB";
    }
    return false;
}

bool SnapshotWriter::Save(const std::vector<camera::Frame>& frames, std::string* error) {
    auto fail = [&](const std::string& what) {
        if (error) *error = what;
        return false;
    };
    {   // Before copying megabytes of pixels.
        std::lock_guard<std::mutex> lock(mutex_);
        if (jobs_.size() + (writing_ ? 1 : 0) + frames.size() > max_queue_) {
            return fail("still saving the previous snapshots");
        }
    }
    if (!HasSpace(error)) return false;
    const std::string stamp = Timestamp();
    std::vector<Job> jobs;
    for (const auto& f : frames) {
        cv::Mat raw = FrameToMat(f);
        if (raw.empty()) {
            return fail("can't save pixel format " + f.pixel_format);
        }
        std::ostringstream name;
        name << stamp << "_" << f.camera_name << "_f" << f.frame_number << ".png";
        jobs.push_back({(std::filesystem::path(dir_) / name.str()).string(), raw.clone()});
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto& j : jobs) jobs_.push_back(std::move(j));
    }
    cv_.notify_all();
    return true;
}

std::string SnapshotWriter::last_path() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_path_;
}

bool SnapshotWriter::Write(const Job& job) {
    std::error_code ec;
    if (!std::filesystem::exists(dir_, ec)) {
        std::filesystem::create_directories(dir_, ec);
        GiveToSudoUser(dir_);
    }
    const std::string part = job.path + ".part";
    try {
        std::vector<uchar> png;
        if (!cv::imencode(".png", job.image, png)) return false;
        std::ofstream out(part, std::ios::binary);
        out.write(reinterpret_cast<const char*>(png.data()), static_cast<std::streamsize>(png.size()));
        out.close();
        if (out) std::filesystem::rename(part, job.path, ec);
        if (!out || ec) {
            std::filesystem::remove(part, ec);
            return false;
        }
    } catch (const cv::Exception& e) {
        LOG_WARN("snapshot") << e.what();
        return false;
    }
    GiveToSudoUser(job.path);
    return true;
}

void SnapshotWriter::Worker() {
    while (true) {
        Job job;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            writing_ = false;
            cv_.wait(lock, [&] { return stopping_ || !jobs_.empty(); });
            if (jobs_.empty()) return;  // stopping and drained
            job = std::move(jobs_.front());
            jobs_.pop_front();
            writing_ = true;
        }
        if (Write(job)) {
            LOG_INFO("snapshot") << "saved " << job.path;
            std::lock_guard<std::mutex> lock(mutex_);
            last_path_ = job.path;
        } else {
            LOG_ERROR("snapshot") << "failed to write " << job.path;
        }
    }
}

}  // namespace turret::stream
