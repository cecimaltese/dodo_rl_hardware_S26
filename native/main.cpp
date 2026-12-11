#include "hardware.hpp"
#include "policy.hpp"

#include <cerrno>
#include <charconv>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <poll.h>
#include <span>
#include <sstream>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>

namespace dodo {

std::atomic<bool> interrupted{false};
static_assert(std::atomic<bool>::is_always_lock_free);

namespace {

struct Options {
    std::string policy, task = "stand", schedule, replay, record;
    ImuOptions imu;
    Command command;
    size_t steps = 1000;
    double control_hz = 0, drive_hz = 200, ramp = 5, hold = 0, takeover = -1;
    bool wait_for_enter = false, check = false;
    int config_fd = -1;
};

int integer(std::string_view text) {
    int value;
    const auto [end, error] = std::from_chars(text.data(), text.data()+text.size(), value);
    require(error == std::errc{} && end == text.data()+text.size(), "Expected an integer");
    return value;
}

Options options(int argc, char** argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg = argv[i];
        auto next = [&]() -> std::string_view {
            require(i + 1 < argc, "Missing value for " + std::string(arg));
            return argv[++i];
        };
        if (arg == "--policy") o.policy = next();
        else if (arg == "--task") o.task = next();
        else if (arg == "--schedule") o.schedule = next();
        else if (arg == "--replay") o.replay = next();
        else if (arg == "--record") o.record = next();
        else if (arg == "--command") {
            for (float& x : o.command.velocity) {
                x = number(next());
                require(std::isfinite(x), "Velocity command exceeds float32 range");
            }
        } else if (arg == "--step-in-place") o.command.step = true;
        else if (arg == "--steps") {
            const int count = integer(next());
            require(count > 0 && count <= 1000000, "--steps must be in [1, 1000000]");
            o.steps = count;
        } else if (arg == "--control-hz") o.control_hz = number(next());
        else if (arg == "--drive-hz") o.drive_hz = number(next());
        else if (arg == "--startup-ramp") o.ramp = number(next());
        else if (arg == "--hold") o.hold = number(next());
        else if (arg == "--takeover") {
            o.takeover = number(next());
            require(o.takeover >= 0, "--takeover must be nonnegative");
        } else if (arg == "--hold-until-enter") o.wait_for_enter = true;
        else if (arg == "--imu-port") o.imu.port = next();
        else if (arg == "--imu-baud") o.imu.baud = integer(next());
        else if (arg == "--imu-hz") o.imu.rate = number(next());
        else if (arg == "--gyro-range-dps") {
            o.imu.gyro_range = number(next());
            require(o.imu.gyro_range > 0, "--gyro-range-dps must be positive");
        } else if (arg == "--accel-range-g") {
            o.imu.accel_range = number(next());
            require(o.imu.accel_range > 0, "--accel-range-g must be positive");
        }
        else if (arg == "--config-fd") o.config_fd = integer(next());
        else if (arg == "--check") o.check = true;
        else throw std::runtime_error("Unknown option: " + std::string(arg));
    }
    require(!o.policy.empty(), "--policy is required");
    require(o.record.empty() || std::string_view(o.record).ends_with(".csv"),
            "Native recordings use --record FILE.csv");
    require(o.task == "stand" || o.task == "flat", "--task must be stand or flat");
    require(o.imu.baud == 0 || o.imu.baud == 115200 || o.imu.baud == 921600, "Unsupported IMU baud");
    require(o.control_hz >= 0 && o.control_hz <= 1000 && o.drive_hz > 0 && o.drive_hz <= 1000 &&
            o.imu.rate >= 1 && o.imu.rate <= 1000 && o.ramp >= 0 && o.hold >= 0,
            "Invalid control, drive or IMU rate, ramp or hold");
    return o;
}

using Schedule = std::vector<std::pair<double, Command>>;

Schedule schedule_for(const Options& o, const Policy& policy) {
    Schedule result;
    if (o.schedule.empty()) result.emplace_back(0, o.command);
    else {
        for (const auto& entry : split(o.schedule, ';')) {
            if (entry.empty()) continue;
            const auto part = split(entry, ':');
            require(part.size() == 2, "Schedule needs t:vx,vy,wz[,step]");
            auto values = split(part[1], ',');
            Command command = o.command;
            if (values.back() == "step") {
                command.step = true;
                values.pop_back();
            }
            require(values.size() == 3, "Schedule needs three velocity components");
            for (size_t i = 0; i < 3; ++i) {
                command.velocity[i] = number(values[i]);
                require(std::isfinite(command.velocity[i]), "Schedule command exceeds float32 range");
            }
            result.emplace_back(number(part[0]), command);
        }
        require(!result.empty(), "Empty command schedule");
        std::stable_sort(result.begin(), result.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    }
    for (auto& [time, command] : result) {
        require(!command.step || policy.can_step(), "This policy has no gait switch for stepping in place");
        command.velocity = policy.clamp_command(command.velocity);
    }
    return result;
}

template <typename Array>
void write_array(std::ostream& out, const Array& array) {
    for (auto value : array) out << ',' << value;
}

void headings(std::ostream& out, std::string_view prefix, size_t count) {
    for (size_t i = 0; i < count; ++i) out << ',' << prefix << i;
}

struct Row {
    double time, lateness, inference, imu_age, imu_request, submit_to_can = NAN;
    Joints action, target;
    Sample sample;
    std::array<double, joint_count> can_age{};
    std::span<const float> obs;
    size_t missed = 0;
    uint64_t sequence = 0;
    Time submitted{};
};

void write_record(std::ostream& out, const std::vector<Row>& rows, size_t obs_dim) {
    out << "t,missed_ticks,lateness_ms,inference_ms,imu_age_ms,imu_request_ms,submit_to_can_enqueue_ms,step_in_place";
    headings(out, "obs", obs_dim);
    headings(out, "action", joint_count);
    headings(out, "target", joint_count);
    headings(out, "command", 3);
    headings(out, "pos", joint_count);
    headings(out, "vel", joint_count);
    headings(out, "torque", joint_count);
    headings(out, "gyro", 3);
    headings(out, "accel", 3);
    headings(out, "quat", 4);
    headings(out, "can_age_ms_", joint_count);
    out << '\n' << std::setprecision(std::numeric_limits<double>::max_digits10);
    for (const auto& row : rows) {
        out << row.time << ',' << row.missed << ',' << row.lateness << ',' << row.inference << ',' << row.imu_age << ','
            << row.imu_request << ',' << row.submit_to_can << ',' << row.sample.command.step;
        write_array(out, row.obs);
        write_array(out, row.action);
        write_array(out, row.target);
        write_array(out, row.sample.command.velocity);
        write_array(out, row.sample.joints.position);
        write_array(out, row.sample.joints.velocity);
        write_array(out, row.sample.joints.torque);
        write_array(out, row.sample.imu.gyro);
        write_array(out, row.sample.imu.accel);
        write_array(out, row.sample.imu.quat);
        write_array(out, row.can_age);
        out << '\n';
    }
}

void summary(const std::vector<Row>& rows) {
    if (rows.empty()) return;
    auto print = [&](std::string_view name, auto get) {
        std::vector<double> values;
        for (const auto& row : rows) {
            const auto value = get(row);
            if (std::isfinite(value)) values.push_back(value);
        }
        if (values.empty()) return;
        std::sort(values.begin(), values.end());
        auto quantile = [&](double q) { return values[size_t(q*(values.size()-1))]; };
        std::cout << name << " [ms] p50 " << quantile(.50) << ", p95 " << quantile(.95)
                  << ", max " << values.back() << '\n';
    };
    std::cout << std::fixed << std::setprecision(3);
    print("IMU request to serial receipt", [](const Row& row) { return row.imu_request; });
    print("IMU receive to observation", [](const Row& row) { return row.imu_age; });
    print("Oldest joint encoder receive to observation", [](const Row& row) {
        return *std::max_element(row.can_age.begin(), row.can_age.end());
    });
    print("Inference", [](const Row& row) { return row.inference; });
    print("Policy wake-up lateness", [](const Row& row) { return row.lateness; });
    print("Target submit to fleet CAN enqueue", [](const Row& row) { return row.submit_to_can; });
    if (std::isfinite(rows.front().lateness)) {
        size_t missed = 0, unconfirmed = 0;
        for (const auto& row : rows) {
            missed += row.missed;
            unconfirmed += !std::isfinite(row.submit_to_can);
        }
        std::cout << "Missed policy deadlines " << missed << ", target batches without enqueue timestamps "
                  << unconfirmed << '\n';
    }
}

Joints blend(const Joints& from, const Joints& to, double alpha) {
    Joints result{};
    for (size_t i = 0; i < joint_count; ++i) result[i] = std::lerp(from[i], to[i], alpha);
    return result;
}

bool entered() {
    pollfd input{STDIN_FILENO, POLLIN, 0};
    const int result = poll(&input, 1, 0);
    if (result < 0 && errno == EINTR) return false;
    require(result >= 0 && !(input.revents & (POLLERR | POLLNVAL)), "Cannot poll operator terminal");
    if (input.revents & (POLLIN | POLLHUP)) {
        char c;
        const auto count = read(STDIN_FILENO, &c, 1);
        require(count > 0, "Operator terminal closed while holding the start pose");
        return c == '\n';
    }
    return false;
}

void run_live(const Options& o, Policy& policy, const Schedule& schedule, const Config& cfg, double dt,
              int supervisor_fd) {
    auto start_pose = cfg.pose.value_or(policy.default_pose());
    for (size_t i = 0; i < joint_count; ++i) {
        const auto& j = cfg.joints[i];
        policy.check_gains(i, j.kp, j.kd);
        if ((o.ramp > 0 || o.hold > 0 || o.wait_for_enter) &&
            (start_pose[i] < j.low || start_pose[i] > j.high))
            throw std::runtime_error("Start pose is outside the command band for " + std::string(wire_order[i]));
    }
    require(dt < cfg.command_watchdog, "Policy period exceeds the command watchdog");
    require(1/o.drive_hz < cfg.feedback_fresh, "CAN refresh period exceeds the feedback window");
    if (o.check) return;
    require(!o.wait_for_enter || isatty(STDIN_FILENO), "--hold-until-enter requires an operator terminal");
    std::ofstream record;
    if (!o.record.empty()) {
        record.open(o.record);
        require(record.is_open(), "Cannot open recording " + o.record);
        record.exceptions(std::ios::badbit | std::ios::failbit);
    }

    std::vector<Row> rows(o.steps);
    size_t recorded = 0;
    std::vector<float> observations(record.is_open() ? o.steps * policy.observation.size() : 0);
    const auto period = duration(dt);
    std::exception_ptr failure;
    {
        Imu imu(cfg, o.imu);
        Drive drive(cfg, imu, o.drive_hz, supervisor_fd);
        auto held = drive.arm();
        auto next = Clock::now();
        auto tick = [&]() {
            next += period;
            const auto now = Clock::now();
            const size_t missed = next < now ? (now - next) / period + 1 : 0;
            next += missed * period;
            std::this_thread::sleep_until(next);
            return missed;
        };
        const auto acknowledge = [&](const DriveSnapshot& state) {
            if (recorded > 0) {
                auto& row = rows[recorded-1];
                if (row.sequence == state.sequence && state.sent != Time{} && state.sent >= row.submitted)
                    row.submit_to_can = 1000*age(state.sent, row.submitted);
            }
        };
        try {
            if (o.ramp > 0) {
                const auto t0 = Clock::now();
                const auto from = held;
                while (!interrupted && age(Clock::now(), t0) < o.ramp + 0.3) {
                    held = blend(from, start_pose, smoothstep(age(Clock::now(), t0)/o.ramp));
                    drive.submit(held);
                    tick();
                }
                held = start_pose;
            }
            const auto hold_start = Clock::now();
            if (o.wait_for_enter) {
                std::cout << "Holding the start pose. Press Enter to start the policy.\n" << std::flush;
            }
            while (!interrupted && (o.wait_for_enter || age(Clock::now(), hold_start) < o.hold)) {
                held = start_pose;
                drive.submit(held);
                tick();
                if (o.wait_for_enter && entered()) break;
            }

            std::cout << "Running " << o.steps << " policy steps at " << 1/dt << " Hz\n" << std::flush;
            const auto takeover = o.takeover >= 0 ? o.takeover : (cfg.pose ? 0.5 : 0);
            const auto takeover_steps = std::max(1.0, std::nearbyint(takeover/dt));
            size_t command_index = 0;
            Joints action{};
            const auto start = Clock::now();
            next = start;
            for (size_t k = 0; k < o.steps && !interrupted; ++k) {
                while (command_index+1 < schedule.size() && schedule[command_index+1].first <= k*dt)
                    ++command_index;
                const auto drive_state = drive.snapshot();
                acknowledge(drive_state);
                Sample sample{drive_state.feedback, imu.sample(), schedule[command_index].second};
                const auto now = Clock::now();
                if (age(now, sample.imu.received) > cfg.feedback_fresh) {
                    drive.estop("Stale IMU feedback at policy observation");
                    break;
                }
                const auto& stamps = sample.joints.received;
                if (std::any_of(stamps.begin(), stamps.end(), [&](Time stamp) {
                    return age(now, stamp) > cfg.feedback_fresh;
                })) {
                    drive.estop("Stale CAN feedback at policy observation");
                    break;
                }
                policy.observe(sample, action, k*dt);
                const auto inference_start = Clock::now();
                action = policy.infer();
                const auto inference_end = Clock::now();
                auto target = policy.targets(action);
                if (takeover > 0) target = blend(held, target, smoothstep((k+1)/takeover_steps));
                for (size_t i = 0; i < joint_count; ++i)
                    target[i] = std::clamp(double(target[i]), cfg.joints[i].low, cfg.joints[i].high);
                if (interrupted) break;
                const auto submitted = Clock::now();
                const auto sequence = drive.submit(target);
                Row& row = rows[recorded++];
                row.time = age(now, start);
                row.lateness = 1000*age(now, next);
                row.inference = 1000*age(inference_end, inference_start);
                row.imu_age = 1000*age(now, sample.imu.received);
                row.imu_request = 1000*age(sample.imu.received, sample.imu.requested);
                row.action = action;
                row.target = target;
                row.sample = sample;
                if (record.is_open()) {
                    auto data = std::span(observations).subspan(k * policy.observation.size(), policy.observation.size());
                    std::copy(policy.observation.begin(), policy.observation.end(), data.begin());
                    row.obs = data;
                }
                row.sequence = sequence;
                row.submitted = submitted;
                for (size_t i = 0; i < joint_count; ++i)
                    row.can_age[i] = 1000*age(now, sample.joints.received[i]);
                row.missed = tick();
            }
            acknowledge(drive.snapshot());
            drive.finish();
        } catch (...) {
            failure = std::current_exception();
        }
    }
    rows.resize(recorded);
    summary(rows);
    if (record.is_open()) {
        write_record(record, rows, policy.observation.size());
        record.close();
        std::cout << "Recorded " << rows.size() << " policy steps to " << o.record << '\n';
    }
    if (failure) std::rethrow_exception(failure);
}

void replay(const Options& o, Policy& policy) {
    std::ifstream input(o.replay);
    std::ofstream out;
    require(input.is_open(), "Cannot open replay frames " + o.replay);
    if (!o.record.empty()) {
        require(o.record != o.replay, "Replay output must be a different file");
        out.open(o.record);
        require(out.is_open(), "Cannot open replay output " + o.record);
    }
    std::vector<Row> rows;
    std::vector<std::vector<float>> observations;
    std::string line;
    size_t count = 0;
    while (std::getline(input, line)) {
        std::istringstream frame(line);
        Sample sample;
        Joints previous;
        double time;
        int step;
        require(bool(frame >> time >> step) && std::isfinite(time) && (step == 0 || step == 1),
                "Invalid replay frame time or gait switch");
        sample.command.step = step;
        require(!step || policy.can_step(), "Replay requests stepping in place without a gait switch");
        auto read_values = [&](auto& array) {
            for (auto& value : array)
                require(bool(frame >> value) && std::isfinite(value), "Invalid replay frame value");
        };
        read_values(sample.command.velocity);
        read_values(sample.joints.position);
        read_values(sample.joints.velocity);
        read_values(sample.imu.gyro);
        read_values(sample.imu.accel);
        read_values(sample.imu.quat);
        read_values(previous);
        frame >> std::ws;
        require(frame.eof(), "Extra values in replay frame");
        policy.observe(sample, previous, time);
        const auto start = Clock::now();
        const auto action = policy.infer();
        const auto end = Clock::now();
        Row& row = rows.emplace_back();
        row.time = time;
        row.inference = 1000*age(end, start);
        row.lateness = row.imu_age = row.imu_request = NAN;
        row.can_age.fill(NAN);
        row.action = action;
        row.target = policy.targets(action);
        row.sample = sample;
        if (out.is_open()) row.obs = observations.emplace_back(policy.observation);
        ++count;
    }
    require(count > 0, "Replay contains no frames");
    if (out.is_open()) {
        write_record(out, rows, policy.observation.size());
        out.close();
        require(bool(out), "Could not write replay output");
    }
    summary(rows);
    std::cout << "Replayed " << count << " policy frames\n";
}

// Only the child opens the buses during the run. The parent waits for it and
// sends disables if it died after arming without reporting a completed disable.
std::atomic<pid_t> controller_pid{0};
static_assert(std::atomic<pid_t>::is_always_lock_free);

template <typename Run>
int supervise(const Config& config, Run run) {
    int channel[2];
    require(pipe2(channel, O_CLOEXEC) == 0, "Could not create the supervisor pipe");
    const auto parent = getpid();
    const auto child = fork();
    if (child < 0) {
        close(channel[0]);
        close(channel[1]);
        throw std::runtime_error("Could not fork the policy controller");
    }
    if (child == 0) {
        close(channel[0]);
        std::signal(SIGPIPE, SIG_IGN);
        if (prctl(PR_SET_PDEATHSIG, SIGTERM) < 0 || getppid() != parent) {
            std::cerr << "Policy supervisor unavailable\n";
            return 1;
        }
        return run(channel[1]);
    }
    close(channel[1]);
    controller_pid = child;
    if (interrupted) kill(child, SIGTERM);
    int status;
    pid_t waited;
    do {
        waited = waitpid(child, &status, 0);
    } while (waited < 0 && errno == EINTR);
    controller_pid = 0;
    bool might_be_powered = false;
    char event;
    ssize_t count;
    do {
        count = read(channel[0], &event, 1);
        if (count > 0) might_be_powered = event == 'A';
    } while (count > 0 || (count < 0 && errno == EINTR));
    close(channel[0]);
    if (might_be_powered) {
        std::cerr << "Policy controller exited without confirming disable. Sending emergency disables.\n";
        if (!emergency_disable(config)) return 1;
    }
    require(waited == child, "Could not wait for policy controller");
    if (WIFSIGNALED(status)) {
        const int sig = WTERMSIG(status);
        std::cerr << "Policy controller terminated by signal " << sig << '\n';
        return 128 + sig;
    }
    return WEXITSTATUS(status);
}

}  // namespace
}  // namespace dodo

int main(int argc, char** argv) {
    using namespace dodo;
    auto stop = [](int) {
        interrupted = true;
        const auto child = controller_pid.load();
        if (child > 0) kill(child, SIGTERM);
    };
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    try {
        if (argc == 1 || (argc == 2 && std::string_view(argv[1]) == "--help")) {
            std::cout << "Usage: dodo_policy --policy FILE [--check | --replay FRAMES]\n"
                         "Live use: motor_service.py --native-policy FILE; see native/README.md\n"
                         "Options: --task stand|flat --command VX VY WZ --schedule SCHEDULE --step-in-place\n"
                         "         --steps N --control-hz HZ --drive-hz HZ --startup-ramp S --hold S\n"
                         "         --hold-until-enter --takeover S --record FILE.csv\n"
                         "         --imu-port PORT --imu-baud BAUD --imu-hz HZ\n"
                         "         --gyro-range-dps DPS --accel-range-g G (firmware v1)\n";
            return 0;
        }
        const auto o = options(argc, argv);
        const auto dispatch = [&](const Config* cfg, int supervisor_fd) {
            if (interrupted) return 130;
            Policy policy(o.policy, o.task);
            const auto schedule = schedule_for(o, policy);
            const auto dt = o.control_hz > 0 ? 1/o.control_hz : policy.step_dt;
            require(dt >= 0.001 && dt <= 1, "Unsupported policy period");
            if (!o.replay.empty()) {
                require(!o.check && !cfg, "Replay cannot be combined with a live handoff or --check");
                replay(o, policy);
            } else if (cfg) {
                run_live(o, policy, schedule, *cfg, dt, supervisor_fd);
            } else {
                require(o.check, "Start a live run with motor_service.py --native-policy");
            }
            if (o.check) std::cout << "Policy check passed (" << policy.observation.size() << " observations)\n";
            return interrupted ? 130 : 0;
        };
        if (o.config_fd >= 3) {
            const auto cfg = Config::read(o.config_fd);
            if (o.check || !o.replay.empty()) return dispatch(&cfg, -1);
            return supervise(cfg, [&](int fd) { return dispatch(&cfg, fd); });
        }
        return dispatch(nullptr, -1);
    } catch (const std::exception& e) {
        std::cerr << "dodo_policy: " << e.what() << '\n';
        return interrupted ? 130 : 1;
    }
}
