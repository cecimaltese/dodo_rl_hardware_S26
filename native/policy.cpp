#include "policy.hpp"

#include <cctype>
#include <map>
#include <numbers>

namespace dodo {

std::vector<std::string> split(std::string_view text, char delimiter) {
    std::vector<std::string> values;
    while (true) {
        const auto end = text.find(delimiter);
        auto field = text.substr(0, end);
        while (!field.empty() && std::isspace(static_cast<unsigned char>(field.front())))
            field.remove_prefix(1);
        while (!field.empty() && std::isspace(static_cast<unsigned char>(field.back())))
            field.remove_suffix(1);
        values.emplace_back(field);
        if (end == text.npos) return values;
        text.remove_prefix(end+1);
    }
}

double number(std::string_view field) {
    size_t end = 0;
    const auto value = std::stod(std::string(field), &end);
    require(end == field.size() && std::isfinite(value), "Expected a finite number: " + std::string(field));
    return value;
}

size_t joint_index(std::string_view name) {
    auto entry = std::find(wire_order.begin(), wire_order.end(), name);
    require(entry != wire_order.end(), "Unknown joint: " + std::string(name));
    return entry - wire_order.begin();
}

Policy::Policy(const std::string& path, const std::string& task) {
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    options.SetInterOpNumThreads(1);
    options.SetGraphOptimizationLevel(ORT_ENABLE_ALL);
    session_ = Ort::Session(env_, path.c_str(), options);
    require(session_.GetInputCount() == 1 && session_.GetOutputCount() == 1,
            "Expected one policy input and one output");
    Ort::AllocatorWithDefaultOptions allocator;
    input_name_ = session_.GetInputNameAllocated(0, allocator).get();
    output_name_ = session_.GetOutputNameAllocated(0, allocator).get();
    const auto meta = session_.GetModelMetadata();
    auto lookup = [&](const char* key) {
        const auto value = meta.LookupCustomMetadataMapAllocated(key, allocator);
        return value ? std::string(value.get()) : std::string();
    };
    auto floats = [](const std::string& list) {
        std::vector<float> values;
        if (!list.empty()) {
            for (const auto& field : split(list, ',')) {
                const float value = number(field);
                require(std::isfinite(value), "Policy metadata value exceeds float32 range");
                values.push_back(value);
            }
        }
        return values;
    };

    auto names = lookup("joint_names");
    auto obs_names = lookup("observation_names");
    auto dims = floats(lookup("observation_dims"));
    auto obs_scales = floats(lookup("observation_scales"));
    auto home = floats(lookup("default_joint_pos"));
    auto scale = floats(lookup("action_scale"));
    if (names.empty()) {
        require(task == "stand", "The Isaac Lab flat policy needs base linear velocity");
        const auto* joint_override = std::getenv("DODO_JOINT_ORDER");
        names = joint_override && *joint_override ? joint_override :
            "hip_left,hip_right,upper_leg_left,upper_leg_right,lower_leg_left,lower_leg_right,foot_left,foot_right";
        const Joints default_wire{0, 0, 0.2, 0.2, -0.5, -0.5, 0.3, 0.3};
        for (const auto& name : split(names, ',')) home.push_back(default_wire[joint_index(name)]);
        scale = {0.5};
        obs_names = "base_ang_vel,projected_gravity,joint_pos_rel,joint_vel,last_action";
        dims = {3, 3, 8, 8, 8};
    }
    const auto joints = split(names, ',');
    require(joints.size() == joint_count && home.size() == joint_count &&
            (scale.size() == 1 || scale.size() == joint_count), "Invalid policy joint metadata");
    std::array<bool, joint_count> seen{};
    for (size_t i = 0; i < joint_count; ++i) {
        wire_[i] = joint_index(joints[i]);
        require(!seen[wire_[i]], "Duplicate joint: " + joints[i]);
        seen[wire_[i]] = true;
        home_[i] = home[i];
        scale_[i] = scale.size() == 1 ? scale.front() : scale[i];
    }

    auto get_number = [&](const char* key, double fallback) {
        const auto field = lookup(key);
        return field.empty() ? fallback : number(field);
    };
    step_dt = get_number("step_dt", step_dt);
    phase_period_ = get_number("phase_period", 0);
    threshold_ = get_number("phase_command_threshold", 0.1);
    require(step_dt > 0 && threshold_ >= 0, "Invalid policy timing");
    const auto gate = lookup("phase_gate");
    require(gate.empty() || gate == "command" || gate == "gait_switch", "Unknown phase_gate: " + gate);
    gait_switch_ = gate == "gait_switch";

    command_ranges_ = floats(lookup("command_ranges"));
    require(command_ranges_.empty() || command_ranges_.size() == 6, "Invalid command_ranges");
    for (size_t i = 0; i < command_ranges_.size(); i += 2)
        require(command_ranges_[i] <= command_ranges_[i+1], "Reversed command range");
    stiffness_ = floats(lookup("joint_stiffness"));
    damping_ = floats(lookup("joint_damping"));
    require((stiffness_.empty() && damping_.empty()) ||
            (stiffness_.size() == joint_count && damping_.size() == joint_count),
            "Invalid policy gains");

    const std::map<std::string, std::pair<Signal, size_t>> known{
        {"base_ang_vel", {Signal::gyro, 3}}, {"projected_gravity", {Signal::gravity, 3}},
        {"command", {Signal::command, 3}}, {"velocity_commands", {Signal::command, 3}},
        {"phase", {Signal::phase, 2}}, {"joint_pos", {Signal::position, joint_count}},
        {"joint_pos_rel", {Signal::position, joint_count}}, {"joint_vel", {Signal::velocity, joint_count}},
        {"actions", {Signal::action, joint_count}}, {"last_action", {Signal::action, joint_count}}
    };
    const auto obs = split(obs_names, ',');
    require(obs.size() == dims.size() && (obs_scales.empty() || obs_scales.size() == obs.size()),
            "Invalid observation metadata dimensions");
    size_t width = 0;
    for (size_t i = 0; i < obs.size(); ++i) {
        const auto term = known.find(obs[i]);
        require(term != known.end(), "Unsupported hardware observation: " + obs[i]);
        const auto [signal, count] = term->second;
        require(dims[i] == count, "Wrong observation width: " + obs[i]);
        terms_.push_back({signal, count, obs_scales.empty() ? 1 : obs_scales[i]});
        width += count;
        phase_ |= signal == Signal::phase;
    }
    require(!phase_ || phase_period_ > 0, "A phase term requires a positive period");
    auto input_type = session_.GetInputTypeInfo(0);
    auto output_type = session_.GetOutputTypeInfo(0);
    auto validate = [](const auto& type, int64_t count) {
        const auto tensor = type.GetTensorTypeAndShapeInfo();
        const auto shape = tensor.GetShape();
        require(tensor.GetElementType() == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT &&
                shape.size() == 2 && (shape[0] == 1 || shape[0] == -1) && shape[1] == count,
                "Policy tensor must have shape [1, N] and use float32");
    };
    validate(input_type, width);
    validate(output_type, joint_count);
    observation.resize(width);
    input_shape_ = {1, static_cast<int64_t>(width)};
    input_ = Ort::Value::CreateTensor<float>(memory_, observation.data(), width, input_shape_.data(), 2);
    output_ = Ort::Value::CreateTensor<float>(memory_, action_.data(), joint_count, output_shape_.data(), 2);
    infer();  // Warm up before opening hardware.
}

bool Policy::can_step() const { return phase_ && gait_switch_; }

Vec3 Policy::clamp_command(Vec3 command) const {
    for (size_t i = 0; i < command.size() && !command_ranges_.empty(); ++i)
        command[i] = std::clamp(command[i], command_ranges_[2*i], command_ranges_[2*i+1]);
    return command;
}

void Policy::check_gains(size_t joint, double kp, double kd) const {
    if (stiffness_.empty()) return;
    const auto i = std::find(wire_.begin(), wire_.end(), joint) - wire_.begin();
    require(std::abs(kp - stiffness_[i]) <= 0.02 * stiffness_[i] + 0.01 &&
            std::abs(kd - damping_[i]) <= 0.02 * damping_[i] + 0.002,
            "Configured gains differ from policy gains for " + std::string(wire_order[joint]));
}

Joints Policy::default_pose() const {
    Joints result{};
    for (size_t i = 0; i < joint_count; ++i) result[wire_[i]] = home_[i];
    return result;
}

void Policy::observe(const Sample& sample, const Joints& last_action, double time) {
    const auto command = clamp_command(sample.command.velocity);
    const auto [w, x, y, z] = sample.imu.quat;
    Vec3 gravity{0, 0, -1};
    if (std::abs(w) + std::abs(x) + std::abs(y) + std::abs(z) > 1e-6) {
        gravity = {2*(w*y - x*z), -2*(y*z + w*x), -1 + 2*(x*x + y*y)};
    } else {
        const auto& a = sample.imu.accel;
        const float norm = std::hypot(a[0], a[1], a[2]);
        if (norm > 1e-3) gravity = {-a[0]/norm, -a[1]/norm, -a[2]/norm};
    }
    std::array<float, 2> phase{};
    if (phase_) {
        const bool moving = gait_switch_
            ? sample.command.step || std::hypot(double(command[0]), double(command[1])) +
                  std::abs(command[2]) > threshold_
            : std::hypot(double(command[0]), double(command[1]), double(command[2])) >= threshold_;
        if (moving) {
            const auto theta = 2*std::numbers::pi * std::fmod(time, phase_period_) / phase_period_;
            phase = {float(std::sin(theta)), float(std::cos(theta))};
        }
    }
    auto out = observation.begin();
    for (const auto& term : terms_) {
        for (size_t i = 0; i < term.width; ++i) {
            float value = 0;
            switch (term.signal) {
                case Signal::gyro: value = sample.imu.gyro[i]; break;
                case Signal::gravity: value = gravity[i]; break;
                case Signal::command: value = command[i]; break;
                case Signal::phase: value = phase[i]; break;
                case Signal::position: value = sample.joints.position[wire_[i]] - home_[i]; break;
                case Signal::velocity: value = sample.joints.velocity[wire_[i]]; break;
                case Signal::action: value = last_action[i]; break;
            }
            *out++ = value * term.scale;
        }
    }
}

Joints Policy::infer() {
    const char* input = input_name_.c_str();
    const char* output = output_name_.c_str();
    session_.Run(Ort::RunOptions{nullptr}, &input, &input_, 1, &output, &output_, 1);
    for (float value : action_) require(std::isfinite(value), "Nonfinite policy action");
    return action_;
}

Joints Policy::targets(const Joints& action) const {
    Joints result{};
    for (size_t i = 0; i < joint_count; ++i) {
        const float target = home_[i] + scale_[i]*action[i];
        require(std::isfinite(target), "Nonfinite joint target");
        result[wire_[i]] = target;
    }
    return result;
}

}  // namespace dodo
