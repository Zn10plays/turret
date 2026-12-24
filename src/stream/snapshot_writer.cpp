#include "turret/stream/snapshot_writer.h"

#include <chrono>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>

#include <opencv2/imgcodecs.hpp>
#include <unistd.h>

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

SnapshotWriter::SnapshotWriter(std::string directory)
    : dir_(std::move(directory)), worker_(&SnapshotWriter::Worker, this) {}

SnapshotWriter::~SnapshotWriter() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
    }
    cv_.notify_all();
    worker_.join();
}

bool SnapshotWriter::Save(const std::vector<camera::Frame>& frames) {
    const std::string stamp = Timestamp();
    std::vector<Job> jobs;
    for (const auto& f : frames) {
        cv::Mat raw = FrameToMat(f);
        if (raw.empty()) {
            std::cerr << "\n[Snapshot] can't save pixel format " << f.pixel_format << "\n";
            return false;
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

void SnapshotWriter::Worker() {
    while (true) {
        Job job;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            cv_.wait(lock, [&] { return stopping_ || !jobs_.empty(); });
            if (jobs_.empty()) return;  // stopping and drained
            job = std::move(jobs_.front());
            jobs_.pop_front();
        }

        std::error_code ec;
        if (!std::filesystem::exists(dir_)) {
            std::filesystem::create_directories(dir_, ec);
            GiveToSudoUser(dir_);
        }
        bool ok = false;
        try {
            ok = cv::imwrite(job.path, job.image);
        } catch (const cv::Exception& e) {
            std::cerr << "\n[Snapshot] " << e.what() << "\n";
        }
        if (ok) {
            GiveToSudoUser(job.path);
            std::cout << "\n[Snapshot] saved " << job.path << "\n";
            std::lock_guard<std::mutex> lock(mutex_);
            last_path_ = job.path;
        } else {
            std::cerr << "\n[Snapshot] failed to write " << job.path << "\n";
        }
    }
}

}  // namespace turret::stream
