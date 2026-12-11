#pragma once

#include "common.hpp"
#include <onnxruntime_cxx_api.h>

namespace dodo {

class Policy {
public:
    explicit Policy(const std::string& path, const std::string& task);
    bool can_step() const;
    Vec3 clamp_command(Vec3 command) const;
    void check_gains(size_t joint, double kp, double kd) const;
    Joints default_pose() const;
    void observe(const Sample& sample, const Joints& last_action, double time);
    Joints infer();
    Joints targets(const Joints& action) const;
    double step_dt = 0.02;
    std::vector<float> observation;

private:
    enum class Signal { gyro, gravity, command, phase, position, velocity, action };
    struct Term { Signal signal; size_t width; float scale; };
    Ort::Env env_{ORT_LOGGING_LEVEL_WARNING, "dodo"};
    Ort::Session session_{nullptr};
    Ort::MemoryInfo memory_ = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    Ort::Value input_{nullptr}, output_{nullptr};
    std::string input_name_, output_name_;
    std::array<int64_t, 2> input_shape_{}, output_shape_{1, joint_count};
    Joints action_{}, home_{}, scale_{};
    std::array<size_t, joint_count> wire_{};
    std::vector<Term> terms_;
    std::vector<float> stiffness_, damping_, command_ranges_;
    double phase_period_ = 0, threshold_ = 0.1;
    bool gait_switch_ = false, phase_ = false;
};

}  // namespace dodo
