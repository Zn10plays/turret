#pragma once
// Any camera, also one that is mounted upside down. With
// CameraConfig::upside_down its images are turned by 180 degrees here, together
// with everything that is a position on the sensor (ROI, frame offsets). The
// rest of the program only ever sees upright pictures.
//
// Turned in software: not every sensor can read out both ways.

#include <atomic>
#include <memory>
#include <mutex>
#include <vector>

#include "turret/camera/camera.h"

namespace turret::camera {

class UprightCamera : public Camera {
public:
    explicit UprightCamera(std::unique_ptr<Camera> inner);
    ~UprightCamera() override;

    bool Open() override { return inner_->Open(); }
    void Close() override { inner_->Close(); }
    bool IsOpen() const override { return inner_->IsOpen(); }
    bool IsRemoved() const override { return inner_->IsRemoved(); }
    std::string last_error() const override;
    bool Configure(const CameraConfig& config) override;
    CameraConfig config() const override;
    bool Start(FrameCallback callback) override;
    void Stop() override { inner_->Stop(); }
    bool IsGrabbing() const override { return inner_->IsGrabbing(); }
    bool SetRoiOffset(int offset_x, int offset_y) override;
    bool SetExposure(double us) override { return inner_->SetExposure(us); }
    bool SetGain(double db) override { return inner_->SetGain(db); }
    bool SoftwareTrigger() override { return inner_->SoftwareTrigger(); }
    CameraInfo info() const override { return inner_->info(); }
    double ResultingFrameRate() const override { return inner_->ResultingFrameRate(); }
    int SensorWidth() const override { return inner_->SensorWidth(); }
    int SensorHeight() const override { return inner_->SensorHeight(); }
    CameraLimits limits() const override { return inner_->limits(); }
    CameraReadings Readings() const override { return inner_->Readings(); }

private:
    struct Pool;
    Frame Turn(const Frame& f) const;

    std::unique_ptr<Camera> inner_;
    std::atomic<bool> turned_{false};   // these only change while not grabbing
    std::atomic<int> sensor_width_{0}, sensor_height_{0};
    mutable std::mutex mutex_;
    std::string error_;                 // own, on top of the camera's
    std::shared_ptr<Pool> pool_;        // outlives the camera while frames are held
};

// The same part of the sensor, counted from the opposite corner. Needs a
// complete ROI (no zeros, no centring) and the size of the sensor.
Roi TurnRoi(const Roi& roi, int sensor_width, int sensor_height);

// Bytes per pixel, 0 for formats that share bytes between pixels.
int BytesPerPixel(const std::string& pixel_format);

}  // namespace turret::camera
