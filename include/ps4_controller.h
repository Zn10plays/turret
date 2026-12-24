#pragma once
// PS4 controller via evdev. Callbacks run on the controller worker thread;
// `value` members are atomic so the main loop may poll them safely.
#include <iostream>
#include <functional>
#include <string>
#include <thread>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <fstream>
#include <chrono>
#include <fcntl.h>
#include <unistd.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <linux/input.h>

// ---------------------------------------------------------
// Component Classes
// ---------------------------------------------------------

class Button {
public:
    std::atomic<bool> value{false};

    void pressed(std::function<void()> cb)   { on_press = std::move(cb); }
    void unpressed(std::function<void()> cb) { on_release = std::move(cb); }

    void update(bool state) {
        if (state != value.load()) {
            value = state;
            if (state && on_press) on_press();
            else if (!state && on_release) on_release();
        }
    }

private:
    std::function<void()> on_press;
    std::function<void()> on_release;
};

class Axis {
public:
    std::atomic<float> value{0.0f};

    void changed(std::function<void(float)> cb) { on_change = std::move(cb); }

    void update(float new_val) {
        if (std::abs(new_val - value.load()) > 0.001f) {
            value = new_val;
            if (on_change) on_change(new_val);
        }
    }

private:
    std::function<void(float)> on_change;
};

struct AxisCalibration {
    int min = 0;
    int max = 255;

    float normalize_stick(int raw, float deadzone = 0.05f) const {
        float center = (min + max) / 2.0f;
        float span = (max - min) / 2.0f;
        if (span == 0.0f) return 0.0f;

        float normalized = (raw - center) / span;

        if (std::abs(normalized) < deadzone) return 0.0f;
        if (normalized > 1.0f) return 1.0f;
        if (normalized < -1.0f) return -1.0f;
        return normalized;
    }

    float normalize_trigger(int raw) const {
        if (max == min) return 0.0f;
        float normalized = static_cast<float>(raw - min) / static_cast<float>(max - min);
        if (normalized < 0.0f) return 0.0f;
        if (normalized > 1.0f) return 1.0f;
        return normalized;
    }
};

// ---------------------------------------------------------
// PS4 Controller Manager
// ---------------------------------------------------------

class PS4Controller {
public:
    // Face Buttons & Aliases
    Button cross, square, triangle, circle;
    Button& a = cross;
    Button& x = square;
    Button& y = triangle;
    Button& b = circle;

    // Bumpers & Stick Clicks
    Button l1, r1;
    Button l3, r3;

    // Center / System Buttons
    Button share, options, ps;

    // D-Pad
    Button dpad_up, dpad_down, dpad_left, dpad_right;

    // Analog Triggers (0.0 to 1.0)
    Axis l2, r2;

    // Analog Sticks (-1.0 to 1.0)
    Axis left_stick_x, left_stick_y;
    Axis right_stick_x, right_stick_y;

    explicit PS4Controller(float stick_deadzone = 0.05f)
        : fd(-1), running(false), deadzone(stick_deadzone) {}

    ~PS4Controller() { stop(); }

    // Disconnect callback registration
    void disconnected(std::function<void()> cb) {
        on_disconnect = std::move(cb);
    }

    bool openDevice(std::string device_path = "") {
        if (device_path.empty()) {
            device_path = autoDetect();
        }

        if (device_path.empty()) {
            std::cerr << "[PS4Controller] Error: No PS4 Controller found.\n";
            return false;
        }

        fd = open(device_path.c_str(), O_RDONLY | O_NONBLOCK);
        if (fd < 0) {
            std::cerr << "[PS4Controller] Failed to open " << device_path 
                      << ". Ensure user is in 'input' group: sudo usermod -aG input $USER\n";
            return false;
        }

        calibrateAxis(ABS_X,  cal_lx);
        calibrateAxis(ABS_Y,  cal_ly);
        calibrateAxis(ABS_RX, cal_rx);
        calibrateAxis(ABS_RY, cal_ry);
        calibrateAxis(ABS_Z,  cal_l2);
        calibrateAxis(ABS_RZ, cal_r2);

        std::cout << "[PS4Controller] Connected to " << device_path << "\n";
        return true;
    }

    void start() {
        if (fd < 0 || running) return;
        running = true;
        worker = std::thread(&PS4Controller::loop, this);
    }

    void stop() {
    running = false;

    // Always join or detach if the thread is joinable
    if (worker.joinable()) {
        if (std::this_thread::get_id() == worker.get_id()) {
            worker.detach();
        } else {
            worker.join();
        }
    }

    if (fd >= 0) {
        close(fd);
        fd = -1;
    }
}

    bool isConnected() const {
        return running && fd >= 0;
    }

private:
    int fd;
    std::atomic<bool> running;
    std::thread worker;
    std::function<void()> on_disconnect;
    float deadzone;

    AxisCalibration cal_lx, cal_ly, cal_rx, cal_ry, cal_l2, cal_r2;

    void handleDisconnect() {
        bool expected = true;
        if (running.compare_exchange_strong(expected, false)) {
            if (on_disconnect) {
                on_disconnect();
            }
        }
    }

    void calibrateAxis(int axis_code, AxisCalibration& cal) {
        struct input_absinfo abs{};
        if (ioctl(fd, EVIOCGABS(axis_code), &abs) >= 0) {
            cal.min = abs.minimum;
            cal.max = abs.maximum;
        }
    }

    std::string autoDetect() {
        std::ifstream proc("/proc/bus/input/devices");
        std::string line, found_event;
        bool is_ps4 = false;

        while (std::getline(proc, line)) {
            if (line.find("Wireless Controller") != std::string::npos ||
                line.find("Sony Interactive") != std::string::npos ||
                line.find("DualShock 4") != std::string::npos) {
                is_ps4 = true;
            }
            if (is_ps4 && line.find("Handlers=") != std::string::npos) {
                size_t pos = line.find("event");
                if (pos != std::string::npos) {
                    std::string ev = line.substr(pos);
                    found_event = "/dev/input/" + ev.substr(0, ev.find(' '));
                    break;
                }
            }
            if (line.empty()) is_ps4 = false;
        }
        return found_event;
    }

    void loop() {
        struct pollfd pfd;
        pfd.fd = fd;
        pfd.events = POLLIN;

        while (running) {
            int ret = poll(&pfd, 1, 100);

            if (ret < 0) {
                if (errno == EINTR) continue;
                // Poll error: device likely disconnected
                handleDisconnect();
                break;
            }

            // Linux kernel signals device removal via POLLHUP, POLLERR, or POLLNVAL
            if (pfd.revents & (POLLHUP | POLLERR | POLLNVAL)) {
                handleDisconnect();
                break;
            }

            if (ret > 0 && (pfd.revents & POLLIN)) {
                struct input_event ev;
                while (true) {
                    ssize_t bytes = read(fd, &ev, sizeof(ev));
                    if (bytes < 0) {
                        if (errno == EAGAIN || errno == EWOULDBLOCK) {
                            break; // No more data right now
                        }
                        if (errno == ENODEV) { // Node removed / USB unplugged
                            handleDisconnect();
                            return;
                        }
                        break;
                    }
                    if (bytes == 0) { // EOF
                        handleDisconnect();
                        return;
                    }

                    if (ev.type == EV_KEY) {
                        bool down = (ev.value == 1);
                        switch (ev.code) {
                            case BTN_SOUTH:   cross.update(down); break;
                            case BTN_EAST:    circle.update(down); break;
                            case BTN_WEST:    square.update(down); break;
                            case BTN_NORTH:   triangle.update(down); break;
                            case BTN_TL:      l1.update(down); break;
                            case BTN_TR:      r1.update(down); break;
                            case BTN_SELECT:  share.update(down); break;
                            case BTN_START:   options.update(down); break;
                            case BTN_MODE:    ps.update(down); break;
                            case BTN_THUMBL:  l3.update(down); break;
                            case BTN_THUMBR:  r3.update(down); break;
                        }
                    } 
                    else if (ev.type == EV_ABS) {
                        switch (ev.code) {
                            case ABS_X:  
                                left_stick_x.update(cal_lx.normalize_stick(ev.value, deadzone)); 
                                break;
                            case ABS_Y:  
                                left_stick_y.update(-cal_ly.normalize_stick(ev.value, deadzone)); 
                                break;
                            case ABS_RX: 
                                right_stick_x.update(cal_rx.normalize_stick(ev.value, deadzone)); 
                                break;
                            case ABS_RY: 
                                right_stick_y.update(-cal_ry.normalize_stick(ev.value, deadzone)); 
                                break;
                            case ABS_Z:  
                                l2.update(cal_l2.normalize_trigger(ev.value)); 
                                break;
                            case ABS_RZ: 
                                r2.update(cal_r2.normalize_trigger(ev.value)); 
                                break;
                            case ABS_HAT0X:
                                dpad_left.update(ev.value < 0);
                                dpad_right.update(ev.value > 0);
                                break;
                            case ABS_HAT0Y:
                                dpad_up.update(ev.value < 0);
                                dpad_down.update(ev.value > 0);
                                break;
                        }
                    }
                }
            }
        }
    }
};