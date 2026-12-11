#pragma once

#include "common.hpp"
#include <memory>
#include <optional>

namespace dodo {

struct JointConfig {
    bool odrive;
    int address, feedback_id;
    double zero, scale, torque_scale;
    double low, high, stop_low, stop_high;
    double kp, kd, damping_kd, torque_limit;
    double velocity_max, current_max;
    Time handoff_encoder{};
};

struct Config {
    std::string dm_bus, od_bus;
    std::array<JointConfig, joint_count> joints;
    std::array<std::array<double, 3>, 3> imu_rotation;
    std::array<double, 4> imu_rotation_conjugate;
    double velocity_limit, overtravel, feedback_fresh, feedback_watchdog, command_watchdog;
    double unpark, damping_time, damping_resend, damping_slow, damping_runaway;
    double gyro_range_v1, accel_range_v1, gyro_range_v2, accel_range_v2;
    int min_queue;
    std::optional<Joints> pose;
    static Config read(int fd);
};

struct ImuOptions {
    std::string port = "/dev/ttyACM0";
    int baud = 0;
    double rate = 100, gyro_range = 0, accel_range = 0;
};

class Imu {
public:
    Imu(const Config& config, const ImuOptions& options);
    ~Imu();
    ImuSample sample() const;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

struct DriveSnapshot {
    Feedback feedback;
    Time sent{};
    uint64_t sequence = 0;
};

class Drive {
public:
    Drive(const Config& config, const Imu& imu, double refresh_hz, int supervisor_fd);
    ~Drive();
    Joints arm();
    DriveSnapshot snapshot() const;
    uint64_t submit(const Joints& target);
    void estop(const char* reason);
    void finish();
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

bool emergency_disable(const Config& config) noexcept;

}  // namespace dodo
