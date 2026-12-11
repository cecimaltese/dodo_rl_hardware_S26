#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace dodo {

using Clock = std::chrono::steady_clock;
using Time = Clock::time_point;
using Seconds = std::chrono::duration<double>;
using Vec3 = std::array<float, 3>;
using Quat = std::array<float, 4>;
constexpr size_t joint_count = 8;
using Joints = std::array<float, joint_count>;

inline constexpr std::array<std::string_view, joint_count> wire_order{
    "hip_left", "hip_right", "upper_leg_left", "upper_leg_right",
    "lower_leg_left", "lower_leg_right", "foot_left", "foot_right"
};

extern std::atomic<bool> interrupted;

inline void require(bool condition, std::string_view error) {
    if (!condition) throw std::runtime_error(std::string(error));
}

inline double age(Time now, Time then) {
    return then == Time{} ? INFINITY : Seconds(now - then).count();
}

inline Clock::duration duration(double seconds) {
    return std::chrono::duration_cast<Clock::duration>(Seconds(seconds));
}

inline double smoothstep(double x) {
    x = std::clamp(x, 0.0, 1.0);
    return x*x*(3.0 - 2.0*x);
}

struct ImuSample {
    Vec3 gyro{}, accel{};
    Quat quat{};
    Time received{}, requested{};
};

struct Feedback {
    Joints position{}, velocity{}, torque{};
    std::array<Time, joint_count> received{};
};

struct Command {
    Vec3 velocity{};
    bool step = false;
};

struct Sample {
    Feedback joints;
    ImuSample imu;
    Command command;
};

std::vector<std::string> split(std::string_view text, char delimiter);
double number(std::string_view field);
size_t joint_index(std::string_view name);

}  // namespace dodo
