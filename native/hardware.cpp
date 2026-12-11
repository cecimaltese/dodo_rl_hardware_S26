#include "hardware.hpp"

#include <boost/json.hpp>
#include <bit>
#include <cerrno>
#include <charconv>
#include <condition_variable>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <iostream>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <mutex>
#include <net/if.h>
#include <numbers>
#include <poll.h>
#include <sstream>
#include <sys/eventfd.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <utility>

namespace dodo {
namespace {

[[noreturn]] void io_error(const std::string& operation) {
    throw std::system_error(errno, std::generic_category(), operation);
}

class Fd {
public:
    explicit Fd(int fd) : fd_(fd) { if (fd < 0) io_error("open descriptor"); }
    ~Fd() { if (fd_ >= 0) ::close(fd_); }
    Fd(const Fd&) = delete;
    Fd& operator=(const Fd&) = delete;
    Fd(Fd&& other) noexcept : fd_(std::exchange(other.fd_, -1)) {}
    operator int() const { return fd_; }
private:
    int fd_;
};

double field(const boost::json::object& object, const char* key) {
    const auto value = object.at(key).to_number<double>();
    require(std::isfinite(value), std::string("Invalid configuration field: ") + key);
    return value;
}

template <typename Array>
void read_array(Array& destination, const boost::json::value& value) {
    const auto& array = value.as_array();
    require(array.size() == destination.size(), "Invalid configuration array size");
    for (size_t i = 0; i < array.size(); ++i) {
        destination[i] = array[i].to_number<double>();
        require(std::isfinite(destination[i]), "Nonfinite configuration value");
    }
}

bool ready(int fd, short events, Time deadline) {
    while (!interrupted && Clock::now() < deadline) {
        pollfd p{fd, events, 0};
        const auto ms = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now()).count();
        const int result = poll(&p, 1, std::max<int64_t>(0, ms));
        if (result < 0 && errno != EINTR) io_error("poll");
        if (p.revents & (POLLERR | POLLHUP | POLLNVAL))
            throw std::runtime_error("Device disconnected while polling");
        if (p.revents & events) return true;
    }
    return false;
}

class Serial {
public:
    Serial(const std::string& path, int baud) : fd_(open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC)) {
        if (flock(fd_, LOCK_EX | LOCK_NB) < 0) io_error("Lock IMU port " + path);
        if (ioctl(fd_, TIOCEXCL) < 0) io_error("Claim IMU port " + path);
        try {
            termios settings{};
            if (tcgetattr(fd_, &settings) < 0) io_error("Read IMU terminal settings");
            cfmakeraw(&settings);
            settings.c_cflag |= CLOCAL | CREAD;
            settings.c_cflag &= ~CRTSCTS;
            const auto speed = baud == 921600 ? B921600 : B115200;
            if (cfsetispeed(&settings, speed) < 0 || cfsetospeed(&settings, speed) < 0 ||
                tcsetattr(fd_, TCSANOW, &settings) < 0) io_error("Configure IMU terminal");
        } catch (...) {
            ioctl(fd_, TIOCNXCL);
            throw;
        }
    }

    ~Serial() { ioctl(fd_, TIOCNXCL); }

    bool query(char request, double timeout, std::string_view prefix, std::string& line,
               Time& requested, Time& received) {
        if (tcflush(fd_, TCIFLUSH) < 0) io_error("Flush IMU");
        requested = Clock::now();
        if (write(fd_, &request, 1) != 1) io_error("Write IMU request");
        const auto deadline = requested + duration(timeout);
        line.clear();
        bool overflow = false;
        while (ready(fd_, POLLIN, deadline)) {
            char buffer[128];
            const auto bytes = read(fd_, buffer, sizeof(buffer));
            if (bytes < 0 && errno != EAGAIN && errno != EINTR) io_error("Read IMU");
            const auto now = Clock::now();
            for (ssize_t i = 0; i < bytes; ++i) {
                if (buffer[i] == '\n') {
                    if (!overflow && line.starts_with(prefix)) {
                        received = now;
                        return true;
                    }
                    line.clear();
                    overflow = false;
                } else if (line.size() < 256) {
                    line.push_back(buffer[i]);
                } else {
                    overflow = true;
                }
            }
        }
        return false;
    }

private:
    Fd fd_;
};

int parse_imu(const std::string& line, std::array<double, 12>& data) {
    if (!line.starts_with("ALL ")) return 0;
    const char* field = line.data() + 4;
    const char* end = line.data() + line.size();
    int count = 0;
    while (field < end) {
        while (field < end && (*field == ' ' || *field == '\t' || *field == '\r')) ++field;
        if (field == end) break;
        if (count == 12) return 0;
        if (*field == '+') ++field;
        const auto result = std::from_chars(field, end, data[count]);
        if (result.ec != std::errc{} || !std::isfinite(data[count])) return 0;
        field = result.ptr;
        if (field < end && *field != ' ' && *field != '\t' && *field != '\r') return 0;
        ++count;
    }
    return count == 8 || count == 12 ? count : 0;
}

Vec3 rotate(const Config& config, const double* v, double scale) {
    Vec3 result{};
    for (size_t i = 0; i < 3; ++i) {
        const auto& row = config.imu_rotation[i];
        result[i] = scale*(row[0]*v[0] + row[1]*v[1] + row[2]*v[2]);
    }
    return result;
}

Quat rotate_quat(const Config& config, const double* q) {
    const auto& [a, b, c, d] = config.imu_rotation_conjugate;
    const auto w = q[0], x = q[1], y = q[2], z = q[3];
    return {float(w*a - x*b - y*c - z*d), float(w*b + x*a + y*d - z*c),
            float(w*c - x*d + y*a + z*b), float(w*d + x*c - y*b + z*a)};
}

}  // namespace

Config Config::read(int fd) {
    Fd source(fd);
    std::string text;
    char part[4096];
    ssize_t count;
    while ((count = ::read(source, part, sizeof(part))) > 0) {
        text.append(part, count);
        require(text.size() <= 65536, "Native handoff configuration too large");
    }
    if (count < 0) io_error("Read native handoff");
    const auto json = boost::json::parse(text);
    const auto& root = json.as_object();
    require(root.at("version").as_int64() == 1, "Unsupported native handoff version");
    Config config{};
    config.dm_bus = root.at("dm_bus").as_string().c_str();
    config.od_bus = root.at("od_bus").as_string().c_str();
    require(!config.dm_bus.empty() && !config.od_bus.empty(), "Missing CAN interface");
    config.velocity_limit = field(root, "velocity_limit");
    config.overtravel = field(root, "overtravel");
    config.feedback_fresh = field(root, "feedback_fresh");
    config.feedback_watchdog = field(root, "feedback_watchdog");
    config.command_watchdog = field(root, "command_watchdog");
    config.unpark = field(root, "unpark");
    config.damping_time = field(root, "damping_time");
    config.damping_resend = field(root, "damping_resend");
    config.damping_slow = field(root, "damping_slow");
    config.damping_runaway = field(root, "damping_runaway");
    config.gyro_range_v1 = field(root, "gyro_range_v1");
    config.accel_range_v1 = field(root, "accel_range_v1");
    config.gyro_range_v2 = field(root, "gyro_range_v2");
    config.accel_range_v2 = field(root, "accel_range_v2");
    config.min_queue = root.at("min_queue").as_int64();
    const auto& rotation = root.at("imu_rotation").as_array();
    require(rotation.size() == 3, "Invalid IMU rotation");
    for (size_t i = 0; i < 3; ++i) read_array(config.imu_rotation[i], rotation[i]);
    read_array(config.imu_rotation_conjugate, root.at("imu_rotation_conjugate"));
    if (!root.at("pose").is_null()) read_array(config.pose.emplace(), root.at("pose"));
    const auto& joints = root.at("joints").as_object();
    require(joints.size() == joint_count, "Native policy requires all eight calibrated joints");
    for (size_t i = 0; i < joint_count; ++i) {
        const auto& j = joints.at(std::string(wire_order[i])).as_object();
        auto& dst = config.joints[i];
        dst = {j.at("odrive").as_bool(), int(j.at("address").as_int64()), int(j.at("feedback_id").as_int64()),
               field(j, "zero"), field(j, "scale"), field(j, "torque_scale"),
               field(j, "low"), field(j, "high"), field(j, "stop_low"), field(j, "stop_high"),
               field(j, "kp"), field(j, "kd"), field(j, "damping_kd"), field(j, "torque_limit"),
               field(j, "velocity_max"), field(j, "current_max"), {}};
        if (dst.odrive) {
            const auto ns = j.at("encoder_ns").as_int64();
            dst.handoff_encoder = Time{std::chrono::nanoseconds(ns)};
            require(ns > 0 && dst.handoff_encoder <= Clock::now() &&
                    dst.velocity_max > 0 && dst.current_max > 0, "Invalid ODrive handoff state");
        }
        require(dst.scale != 0 && dst.torque_scale != 0 && dst.stop_low < dst.low &&
                dst.low < dst.high && dst.high < dst.stop_high && dst.kp > 0 && dst.kd > 0 &&
                dst.damping_kd > 0 && dst.torque_limit > 0 &&
                dst.address >= 0 && dst.address <= (dst.odrive ? 63 : 15) &&
                dst.feedback_id >= 0 && dst.feedback_id <= int(CAN_SFF_MASK),
                "Invalid calibration or gains for " + std::string(wire_order[i]));
    }
    return config;
}

struct Imu::Impl {
    const Config& config;
    std::unique_ptr<Serial> serial;
    double gyro_scale = 0, accel_scale = 0;
    mutable std::mutex mutex;
    ImuSample latest;
    std::exception_ptr error;
    std::jthread worker;

    void connect(const ImuOptions& options, std::stop_token stop) {
        std::string line;
        Time requested, received;
        std::array<double, 12> data{};
        int count = 0;
        for (const int baud : {921600, 115200}) {
            if (interrupted || stop.stop_requested()) return;
            if (options.baud && options.baud != baud) continue;
            serial = std::make_unique<Serial>(options.port, baud);
            const auto deadline = Clock::now() + duration(2);
            while (!interrupted && !stop.stop_requested() && Clock::now() < deadline)
                std::this_thread::sleep_for(duration(0.02));
            for (int attempt = 0; attempt < 6 && !interrupted && !stop.stop_requested(); ++attempt) {
                if (serial->query('L', 0.5, "ALL ", line, requested, received) &&
                    (count = parse_imu(line, data))) break;
            }
            if (count) {
                std::cout << "IMU " << options.port << " at " << baud << " baud\n";
                break;
            }
            serial.reset();
        }
        require(count > 0, "IMU did not respond to an L request");
        int version = 0;
        double accel = 0, gyro = 0;
        for (int tries = 0; tries < (count == 12 ? 8 : 4) && !interrupted && !stop.stop_requested(); ++tries) {
            if (serial->query('V', 0.2, "VER ", line, requested, received)) {
                std::istringstream response(line);
                std::string tag;
                response >> tag >> version >> accel >> gyro;
                if (response && version >= 2 && accel > 0 && gyro > 0) break;
            }
            std::this_thread::sleep_for(duration(0.05));
        }
        if (accel <= 0 || gyro <= 0) {
            const bool v2 = version >= 2 || count == 12;
            if (accel <= 0)
                accel = v2 ? config.accel_range_v2 : (options.accel_range > 0 ? options.accel_range : config.accel_range_v1);
            if (gyro <= 0)
                gyro = v2 ? config.gyro_range_v2 : (options.gyro_range > 0 ? options.gyro_range : config.gyro_range_v1);
            std::cerr << "IMU range readback unavailable. Using " << accel << " g and " << gyro << " deg/s\n";
        }
        gyro_scale = gyro / 32768 * std::numbers::pi / 180;
        accel_scale = accel / 32768 * 9.80665;
    }

    Impl(const Config& cfg, const ImuOptions& options) : config(cfg) {
        worker = std::jthread([this, options](std::stop_token stop) {
            try {
                connect(options, stop);
                std::string line;
                line.reserve(256);
                auto next = Clock::now();
                const auto period = duration(1/options.rate);
                while (!stop.stop_requested() && !interrupted) {
                    ImuSample sample{};
                    std::array<double, 12> data{};
                    if (serial->query('L', 0.05, "ALL ", line, sample.requested, sample.received)) {
                        const int count = parse_imu(line, data);
                        if (count) {
                            sample.accel = rotate(config, data.data(), accel_scale);
                            sample.gyro = rotate(config, data.data()+3, gyro_scale);
                            if (count == 12 && std::abs(data[8]) + std::abs(data[9]) +
                                    std::abs(data[10]) + std::abs(data[11]) > 1e-6)
                                sample.quat = rotate_quat(config, data.data()+8);
                            const auto valid = [](const auto& values) {
                                return std::all_of(values.begin(), values.end(), [](float v) { return std::isfinite(v); });
                            };
                            if (valid(sample.accel) && valid(sample.gyro) && valid(sample.quat)) {
                                std::scoped_lock lock(mutex);
                                latest = sample;
                            }
                        }
                    }
                    next = std::max(next + period, Clock::now());
                    std::this_thread::sleep_until(next);
                }
            } catch (...) {
                std::scoped_lock lock(mutex);
                error = std::current_exception();
            }
        });
    }
};

Imu::Imu(const Config& config, const ImuOptions& options)
    : impl_(std::make_unique<Impl>(config, options)) {}
Imu::~Imu() = default;

ImuSample Imu::sample() const {
    std::scoped_lock lock(impl_->mutex);
    if (impl_->error) std::rethrow_exception(impl_->error);
    return impl_->latest;
}

namespace {

constexpr uint32_t heartbeat = 0x01, encoder = 0x09, torques = 0x1c;
constexpr uint32_t axis_state = 0x07, controller_mode = 0x0b, input_pos = 0x0c;
constexpr uint32_t limits = 0x0f, pos_gain = 0x1a, vel_gains = 0x1b;
constexpr int idle = 1, closed_loop = 8;
constexpr double dm_position = 12.5, dm_velocity = 10, dm_torque = 28;
static_assert(std::endian::native == std::endian::little && sizeof(float) == 4);

class Can {
public:
    Can(const std::string& channel, const Config& cfg, bool odrive, bool check_queue = true)
        : fd_(socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW)) {
        const auto index = if_nametoindex(channel.c_str());
        if (!index) io_error("Look up CAN interface " + channel);
        ifreq request{};
        require(channel.size() < IFNAMSIZ, "Invalid CAN interface name");
        std::memcpy(request.ifr_name, channel.c_str(), channel.size() + 1);
        if (ioctl(fd_, SIOCGIFFLAGS, &request) < 0) io_error("Read CAN interface flags");
        require(request.ifr_flags & IFF_UP, "CAN interface is down: " + channel);
        if (ioctl(fd_, SIOCGIFTXQLEN, &request) < 0) io_error("Read CAN transmit queue length");
        require(!check_queue || request.ifr_qlen >= cfg.min_queue, "CAN transmit queue is too short: " + channel);
        std::vector<can_filter> filters;
        for (const auto& j : cfg.joints) {
            if (j.odrive != odrive) continue;
            // CAN_ERR_FLAG in the mask would register an error-frame filter.
            const canid_t mask = CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG;
            if (odrive) {
                for (auto cmd : {heartbeat, encoder, torques})
                    filters.push_back({canid_t((j.address << 5) | cmd), mask});
            } else {
                filters.push_back({canid_t(j.feedback_id), mask});
            }
        }
        if (setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(),
                       filters.size()*sizeof(can_filter)) < 0) io_error("Set CAN filters");
        int enabled = 1;
        if (setsockopt(fd_, SOL_SOCKET, SO_TIMESTAMPNS, &enabled, sizeof(enabled)) < 0 ||
            setsockopt(fd_, SOL_SOCKET, SO_RXQ_OVFL, &enabled, sizeof(enabled)) < 0)
            io_error("Set CAN receive metadata");
        sockaddr_can address{};
        address.can_family = AF_CAN;
        address.can_ifindex = index;
        if (bind(fd_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) < 0)
            io_error("Bind CAN interface " + channel);
    }

    int fd() const { return fd_; }

    void send(canid_t id, const void* data, size_t size) {
        can_frame frame{};
        frame.can_id = id;
        frame.len = size;
        std::memcpy(frame.data, data, size);
        if (write(fd_, &frame, sizeof(frame)) != sizeof(frame)) io_error("Send SocketCAN frame");
    }

    bool receive(can_frame& frame, Time& stamp) {
        iovec data{&frame, sizeof(frame)};
        alignas(cmsghdr) char control[CMSG_SPACE(sizeof(timespec)) + CMSG_SPACE(sizeof(uint32_t))];
        msghdr message{};
        message.msg_iov = &data;
        message.msg_iovlen = 1;
        message.msg_control = control;
        message.msg_controllen = sizeof(control);
        const auto count = recvmsg(fd_, &message, 0);
        if (count < 0 && (errno == EAGAIN || errno == EINTR)) return false;
        if (count < 0) io_error("Read SocketCAN frame");
        require(count == sizeof(frame) && !(message.msg_flags & MSG_CTRUNC), "Truncated CAN frame");
        stamp = {};
        for (auto* cmsg = CMSG_FIRSTHDR(&message); cmsg; cmsg = CMSG_NXTHDR(&message, cmsg)) {
            if (cmsg->cmsg_level != SOL_SOCKET) continue;
            if (cmsg->cmsg_type == SO_RXQ_OVFL) {
                uint32_t dropped;
                std::memcpy(&dropped, CMSG_DATA(cmsg), sizeof(dropped));
                if (dropped != dropped_) {
                    dropped_ = dropped;
                    throw std::runtime_error("Kernel dropped CAN receive frames");
                }
            } else if (cmsg->cmsg_type == SCM_TIMESTAMPNS) {
                timespec wall{};
                std::memcpy(&wall, CMSG_DATA(cmsg), sizeof(wall));
                const auto received = std::chrono::system_clock::time_point{
                    std::chrono::seconds(wall.tv_sec) + std::chrono::nanoseconds(wall.tv_nsec)};
                const auto elapsed = std::chrono::system_clock::now() - received;
                if (elapsed >= decltype(elapsed)::zero())
                    stamp = Clock::now() - std::chrono::duration_cast<Clock::duration>(elapsed);
            }
        }
        return true;
    }

private:
    Fd fd_;
    uint32_t dropped_ = 0;
};

template <typename T>
T load_bytes(const uint8_t* data) {
    T value;
    std::memcpy(&value, data, sizeof(value));
    return value;
}

int encode(double value, double lo, double hi, int max) {
    return int((std::clamp(value, lo, hi) - lo)*max/(hi-lo));
}

double decode(int value, double extent, int max) {
    return value*(2*extent)/max - extent;
}

std::array<uint8_t, 8> mit(double q, double kp, double kd) {
    const auto position = encode(q, -dm_position, dm_position, 65535);
    const auto velocity = encode(0, -dm_velocity, dm_velocity, 4095);
    const auto torque = encode(0, -dm_torque, dm_torque, 4095);
    const auto p = encode(kp, 0, 500, 4095), d = encode(kd, 0, 5, 4095);
    return {uint8_t(position >> 8), uint8_t(position), uint8_t(velocity >> 4),
            uint8_t((velocity << 4) | (p >> 8)), uint8_t(p), uint8_t(d >> 4),
            uint8_t((d << 4) | (torque >> 8)), uint8_t(torque)};
}

void set_motor_state(Can& bus, const JointConfig& j, bool enabled) {
    if (j.odrive) {
        const uint32_t state = enabled ? closed_loop : idle;
        bus.send((j.address << 5) | axis_state, &state, sizeof(state));
    } else {
        std::array<uint8_t, 8> data{};
        data.fill(0xff);
        data.back() = enabled ? 0xfc : 0xfd;
        bus.send(j.address, data.data(), data.size());
    }
}

bool disable_motors(const Config& cfg, Can* dm, Can* od) noexcept {
    bool success = true;
    for (size_t i = 0; i < joint_count; ++i) {
        const auto& j = cfg.joints[i];
        auto* bus = j.odrive ? od : dm;
        bool sent = false;
        for (int retry = 0; bus && retry < 25; ++retry) {
            try {
                set_motor_state(*bus, j, false);
                sent = true;
                break;
            } catch (...) {
                std::this_thread::sleep_for(duration(0.002));
            }
        }
        if (!sent) std::cerr << "Failed to send disable to " << wire_order[i] << '\n';
        success &= sent;
    }
    return success;
}

struct MotorState {
    double raw_position = 0;
    Time encoder_time{}, drive_time{}, torque_time{};
    int state = 0;
    uint32_t fault = 0;
};

}  // namespace

bool emergency_disable(const Config& cfg) noexcept {
    auto open_bus = [&cfg](const std::string& channel, bool odrive) -> std::unique_ptr<Can> {
        try {
            return std::make_unique<Can>(channel, cfg, odrive, false);
        } catch (const std::exception& e) {
            std::cerr << "Emergency disable could not open " << channel << ": " << e.what() << '\n';
            return nullptr;
        }
    };
    auto dm = open_bus(cfg.dm_bus, false);
    auto od = open_bus(cfg.od_bus, true);
    return disable_motors(cfg, dm.get(), od.get());
}

struct Drive::Impl {
    const Config& cfg;
    const Imu& imu;
    Can dm, od;
    Fd event{eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC)};
    Clock::duration period;
    int supervisor_fd;
    std::array<MotorState, joint_count> motor{};
    std::array<bool, joint_count> idled{};
    Feedback feedback;
    bool powered = false;

    mutable std::mutex mutex;
    std::condition_variable changed;
    std::exception_ptr error;
    DriveSnapshot latest;
    Joints requested{}, initial_hold{};
    uint64_t requested_sequence = 0;
    Time requested_at{};
    bool armed = false, faulted = false;
    const char* stop_reason = nullptr;
    std::jthread worker;

    Impl(const Config& config, const Imu& sensor, double hz, int supervisor)
        : cfg(config), imu(sensor), dm(config.dm_bus, cfg, false), od(config.od_bus, cfg, true),
          period(duration(1/hz)), supervisor_fd(supervisor) {}

    template <typename T>
    void od_send(const JointConfig& j, uint32_t cmd, const T& payload) {
        od.send((j.address << 5) | cmd, &payload, sizeof(payload));
    }

    void send(const JointConfig& j, double raw, double kp, double kd) {
        if (j.odrive) {
            const std::array<float, 2> data{float(raw), 0};
            require(std::isfinite(data[0]), "Invalid ODrive input position");
            od_send(j, input_pos, data);
        } else {
            const auto data = mit(raw, kp, kd);
            dm.send(j.address, data.data(), data.size());
        }
    }

    void set_state(const JointConfig& j, bool enabled) {
        set_motor_state(j.odrive ? od : dm, j, enabled);
    }

    bool notify_supervisor(char state) noexcept {
        ssize_t result;
        do {
            result = write(supervisor_fd, &state, 1);
        } while (result < 0 && errno == EINTR);
        return result == 1;
    }

    void gains(const JointConfig& j, double kp, double kd) {
        const double ratio = 2*std::numbers::pi / std::abs(j.scale);
        od_send(j, pos_gain, float(kp/kd));
        od_send(j, vel_gains, std::array<float, 2>{float(kd*2*std::numbers::pi/(ratio*ratio)), 0});
    }

    void receive(Can& bus, bool odrive) {
        can_frame frame{};
        Time received;
        for (int count = 0; count < 128 && bus.receive(frame, received); ++count) {
            if (received == Time{} || (frame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)))
                continue;
            const auto* data = frame.data;
            for (size_t i = 0; i < joint_count; ++i) {
                const auto& j = cfg.joints[i];
                auto& m = motor[i];
                if (j.odrive != odrive) continue;
                if (odrive) {
                    if (int(frame.can_id >> 5) != j.address) continue;
                    switch (frame.can_id & 0x1f) {
                        case heartbeat:
                            if (frame.len >= 7) {
                                m.drive_time = received;
                                m.state = data[4];
                                m.fault = load_bytes<uint32_t>(data);
                            }
                            break;
                        case encoder:
                            if (frame.len == 8) {
                                const auto previous = m.encoder_time == Time{} ? j.handoff_encoder : m.encoder_time;
                                if (age(received, previous) > cfg.feedback_watchdog)
                                    throw std::runtime_error(std::string(wire_order[i]) +
                                                             ": encoder stream interrupted, calibration invalid");
                                m.encoder_time = received;
                                m.raw_position = load_bytes<float>(data);
                                feedback.position[i] = (m.raw_position - j.zero)*j.scale;
                                feedback.velocity[i] = load_bytes<float>(data+4)*j.scale;
                            }
                            break;
                        case torques:
                            if (frame.len == 8) {
                                m.torque_time = received;
                                feedback.torque[i] = load_bytes<float>(data+4)*j.torque_scale;
                            }
                            break;
                    }
                } else {
                    if (int(frame.can_id) != j.feedback_id || frame.len != 8 ||
                        (data[0] & 15) != j.address) continue;
                    m.state = data[0] >> 4;
                    m.fault = m.state >= 8 ? m.state : 0;
                    m.encoder_time = m.drive_time = m.torque_time = received;
                    m.raw_position = decode(data[1]*256 + data[2], dm_position, 65535);
                    feedback.position[i] = (m.raw_position - j.zero)*j.scale;
                    feedback.velocity[i] = decode(data[3]*16 + (data[4] >> 4), dm_velocity, 4095)*j.scale;
                    feedback.torque[i] = decode((data[4] & 15)*256 + data[5], dm_torque, 4095)*j.torque_scale;
                }
                feedback.received[i] = m.encoder_time;
                break;
            }
        }
    }

    void wait(Time deadline) {
        std::array<pollfd, 3> fds{{{dm.fd(), POLLIN, 0}, {od.fd(), POLLIN, 0}, {event, POLLIN, 0}}};
        const auto left = std::max(Clock::duration::zero(), deadline - Clock::now());
        const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(left).count();
        const timespec timeout{ns/1000000000, ns%1000000000};
        if (ppoll(fds.data(), fds.size(), &timeout, nullptr) < 0 && errno != EINTR)
            io_error("Poll CAN and target notification");
        for (const auto& p : fds)
            require(!(p.revents & (POLLERR | POLLHUP | POLLNVAL)), "CAN device or notification fd disconnected");
        if (fds[2].revents & POLLIN) {
            uint64_t count;
            if (read(event, &count, sizeof(count)) < 0 && errno != EAGAIN && errno != EINTR)
                io_error("Read target notification");
        }
        receive(dm, false);
        receive(od, true);
    }

    bool fresh(size_t i, Time now) const {
        const auto& m = motor[i];
        return age(now, m.encoder_time) <= cfg.feedback_fresh &&
               age(now, m.torque_time) <= cfg.feedback_watchdog &&
               age(now, m.drive_time) <= cfg.feedback_watchdog;
    }

    bool in_loop(size_t i) const {
        return motor[i].state == (cfg.joints[i].odrive ? closed_loop : 1);
    }

    void safety(size_t i, Time now) {
        const auto& c = cfg.joints[i];
        const auto& m = motor[i];
        const char* reason = nullptr;
        if (!fresh(i, now)) reason = "stale CAN feedback";
        else if (m.fault) reason = "drive reported a fault";
        else if (!in_loop(i)) reason = "drive left closed loop";
        else if (!std::isfinite(feedback.position[i]) || !std::isfinite(feedback.velocity[i]) ||
                 !std::isfinite(feedback.torque[i])) reason = "nonfinite CAN feedback";
        else if (std::abs(feedback.velocity[i]) > cfg.velocity_limit) reason = "velocity limit exceeded";
        else if (feedback.position[i] < c.stop_low - cfg.overtravel ||
                 feedback.position[i] > c.stop_high + cfg.overtravel) reason = "measured stops exceeded";
        else if (std::abs(feedback.torque[i]) > c.torque_limit) {
            set_state(c, false);
            idled[i] = true;
            reason = "torque limit exceeded; joint idled";
        }
        if (reason) throw std::runtime_error(std::string(wire_order[i]) + ": " + reason);
    }

    void imu_safety(Time now) {
        require(age(now, imu.sample().received) <= cfg.feedback_fresh, "Stale IMU feedback");
    }

    void prepare(std::stop_token stop) {
        auto check_stop = [&] {
            require(!stop.stop_requested() && !interrupted, "Interrupted during drive startup");
        };
        auto wait_for = [&](const auto& condition, const char* failure, double timeout = 1) {
            const auto deadline = Clock::now() + duration(timeout);
            while (!condition()) {
                check_stop();
                require(Clock::now() < deadline, failure);
                wait(std::min(deadline, Clock::now() + period));
            }
        };
        wait_for([&] {
            const auto now = Clock::now();
            bool drives_ready = true;
            std::string silent;
            for (size_t i = 0; i < joint_count; ++i) {
                const auto& j = cfg.joints[i];
                if (!j.odrive) continue;
                const auto stamp = motor[i].encoder_time == Time{} ? j.handoff_encoder : motor[i].encoder_time;
                if (age(now, stamp) > cfg.feedback_watchdog) {
                    if (!silent.empty()) silent += ", ";
                    silent += wire_order[i];
                }
                drives_ready &= fresh(i, now);
            }
            if (!silent.empty())
                throw std::runtime_error("No continuous encoder feedback on " + cfg.od_bus +
                                         " during native handoff for " + silent);
            return drives_ready && age(now, imu.sample().received) <= cfg.feedback_fresh;
        }, "Fresh IMU and ODrive feedback required to arm", 12);
        check_stop();
        for (size_t i = 0; i < joint_count; ++i) {
            const auto& j = cfg.joints[i];
            if (!j.odrive) continue;
            if (motor[i].state != idle || motor[i].fault ||
                !std::isfinite(feedback.position[i]) || !std::isfinite(feedback.velocity[i]) ||
                !std::isfinite(feedback.torque[i]) ||
                std::abs(feedback.velocity[i]) > cfg.velocity_limit ||
                std::abs(feedback.torque[i]) > j.torque_limit ||
                feedback.position[i] < j.stop_low - cfg.overtravel ||
                feedback.position[i] > j.stop_high + cfg.overtravel)
                throw std::runtime_error(std::string(wire_order[i]) + ": unsafe state before arm");
        }
        require(notify_supervisor('A'), "Could not notify the supervisor before enabling the motors");
        powered = true;  // Disable on every partial setup failure from this point.
        for (size_t i = 0; i < joint_count; ++i) {
            const auto& j = cfg.joints[i];
            if (!j.odrive) continue;
            gains(j, j.kp, j.kd);
            od_send(j, limits, std::array<float, 2>{float(j.velocity_max), float(j.current_max)});
            od_send(j, controller_mode, std::array<uint32_t, 2>{3, 1});
            send(j, motor[i].raw_position, j.kp, j.kd);
            set_state(j, true);
        }
        wait_for([&] {
            imu_safety(Clock::now());
            for (size_t i = 0; i < joint_count; ++i) {
                if (!cfg.joints[i].odrive) continue;
                if (motor[i].fault) throw std::runtime_error(std::string(wire_order[i]) + ": ODrive fault on arm");
                if (!in_loop(i)) return false;
                safety(i, Clock::now());
            }
            return true;
        }, "ODrive failed to enter closed loop");
        for (const auto& j : cfg.joints) {
            if (j.odrive) continue;
            set_state(j, true);
            send(j, 0, 0, 0);
        }
        wait_for([&] {
            const auto now = Clock::now();
            imu_safety(now);
            for (size_t i = 0; i < joint_count; ++i) {
                const auto& j = cfg.joints[i];
                if (!j.odrive && (!fresh(i, now) || !in_loop(i))) {
                    if (motor[i].fault) throw std::runtime_error(std::string(wire_order[i]) + ": Damiao fault on arm");
                    send(j, 0, 0, 0);
                    return false;
                }
                safety(i, now);
            }
            return true;
        }, "Damiao failed to report enabled");
        const auto from = feedback.position;
        for (size_t i = 0; i < joint_count; ++i)
            initial_hold[i] = std::clamp(double(from[i]), cfg.joints[i].low, cfg.joints[i].high);
        const auto start = Clock::now();
        auto next = start;
        while (true) {
            check_stop();
            const auto now = Clock::now();
            if (now < next) {
                wait(next);
                continue;
            }
            const auto alpha = smoothstep(age(now, start)/cfg.unpark);
            imu_safety(now);
            for (size_t i = 0; i < joint_count; ++i) {
                safety(i, now);
                const auto& j = cfg.joints[i];
                const auto q = std::lerp(from[i], initial_hold[i], alpha);
                send(j, j.zero + q/j.scale, j.kp, j.kd);
            }
            if (alpha >= 1 || from == initial_hold) break;
            next = now + period;
        }
    }

    bool disable() noexcept {
        if (!powered) return true;
        const bool success = disable_motors(cfg, &dm, &od);
        if (success) notify_supervisor('D');
        powered = false;
        return success;
    }

    void damp(std::stop_token stop) noexcept {
        try {
            const auto t0 = Clock::now();
            std::array<bool, joint_count> damping{};
            for (size_t i = 0; i < joint_count; ++i) {
                damping[i] = !idled[i] && fresh(i, t0) && !motor[i].fault && in_loop(i) &&
                             std::isfinite(feedback.velocity[i]) && std::isfinite(motor[i].raw_position);
                if (!damping[i]) set_state(cfg.joints[i], false);
            }
            auto next_send = t0;
            auto next_gains = t0;
            while (!stop.stop_requested() && !interrupted && age(Clock::now(), t0) < cfg.damping_time) {
                wait(next_send);
                const auto now = Clock::now();
                if (now < next_send) continue;
                for (size_t i = 0; i < joint_count; ++i) {
                    if (!damping[i]) continue;
                    const auto& j = cfg.joints[i];
                    const double v = std::abs(feedback.velocity[i]);
                    if (!fresh(i, now) || motor[i].fault || !in_loop(i) ||
                        !std::isfinite(v) || !std::isfinite(motor[i].raw_position) ||
                        v > cfg.damping_runaway*cfg.velocity_limit ||
                        (age(now, t0) > cfg.damping_slow && v > cfg.velocity_limit)) return;
                    if (j.odrive && now >= next_gains) gains(j, 0, j.damping_kd);
                    send(j, motor[i].raw_position, 0, j.damping_kd);
                }
                if (now >= next_gains) next_gains = now + duration(cfg.damping_resend);
                next_send = now + period;
            }
        } catch (const std::exception& e) {
            std::cerr << "Damping ended: " << e.what() << '\n';
        }
    }

    void run(std::stop_token stop) {
        try {
            prepare(stop);
            Joints target = initial_hold;
            uint64_t sequence = 0;
            auto last_command = Clock::now();
            auto next_send = last_command;
            Time sent{};
            {
                std::scoped_lock lock(mutex);
                latest.feedback = feedback;
                armed = true;
                changed.notify_all();
            }
            while (!stop.stop_requested() && !interrupted) {
                wait(next_send);
                if (stop.stop_requested() || interrupted) break;
                const auto now = Clock::now();
                for (size_t i = 0; i < joint_count; ++i) safety(i, now);
                imu_safety(now);
                bool update = false;
                {
                    std::scoped_lock lock(mutex);
                    if (stop_reason) throw std::runtime_error(stop_reason);
                    if (requested_sequence != sequence) {
                        target = requested;
                        sequence = requested_sequence;
                        last_command = requested_at;
                        update = true;
                    }
                }
                require(age(now, last_command) <= cfg.command_watchdog, "Policy command watchdog expired");
                if (update || now >= next_send) {
                    for (size_t i = 0; i < joint_count; ++i) {
                        const auto& j = cfg.joints[i];
                        const auto q = std::clamp(double(target[i]), j.low, j.high);
                        send(j, j.zero + q/j.scale, j.kp, j.kd);
                    }
                    const auto finished = Clock::now();
                    if (update) sent = finished;
                    next_send = finished + period;
                }
                {
                    std::scoped_lock lock(mutex);
                    latest = {feedback, sent, sequence};
                }
            }
        } catch (...) {
            const auto failure = std::current_exception();
            {
                std::scoped_lock lock(mutex);
                faulted = true;
                error = failure;
                changed.notify_all();
            }
            if (armed && !interrupted) {
                try { std::rethrow_exception(failure); }
                catch (const std::exception& e) { std::cerr << "E-stop: " << e.what() << '\n'; }
                damp(stop);
            }
            disable();
            return;
        }
        if (!disable()) {
            std::scoped_lock lock(mutex);
            error = std::make_exception_ptr(std::runtime_error("Failed to disable all drives"));
        }
    }

    void wake() const {
        const uint64_t one = 1;
        if (write(event, &one, sizeof(one)) < 0 && errno != EAGAIN && errno != EINTR)
            io_error("Wake CAN thread");
    }
};

Drive::Drive(const Config& cfg, const Imu& imu, double hz, int supervisor)
    : impl_(std::make_unique<Impl>(cfg, imu, hz, supervisor)) {}
Drive::~Drive() {
    auto& d = *impl_;
    bool faulted;
    {
        std::scoped_lock lock(d.mutex);
        faulted = d.faulted || d.stop_reason;
    }
    if (faulted && d.worker.joinable()) d.worker.join();
}

Joints Drive::arm() {
    auto& d = *impl_;
    std::unique_lock lock(d.mutex);
    d.worker = std::jthread([&d](std::stop_token stop) { d.run(stop); });
    d.changed.wait(lock, [&] { return d.armed || d.error; });
    if (d.error) std::rethrow_exception(d.error);
    return d.initial_hold;
}

DriveSnapshot Drive::snapshot() const {
    std::scoped_lock lock(impl_->mutex);
    if (impl_->error) std::rethrow_exception(impl_->error);
    return impl_->latest;
}

uint64_t Drive::submit(const Joints& target) {
    auto& d = *impl_;
    uint64_t sequence;
    for (float q : target) require(std::isfinite(q), "Nonfinite drive target");
    {
        std::scoped_lock lock(d.mutex);
        if (d.error) std::rethrow_exception(d.error);
        d.requested = target;
        d.requested_at = Clock::now();
        sequence = ++d.requested_sequence;
    }
    d.wake();
    return sequence;
}

void Drive::estop(const char* reason) {
    auto& d = *impl_;
    {
        std::scoped_lock lock(d.mutex);
        if (!d.stop_reason) d.stop_reason = reason;
    }
    d.wake();
}

void Drive::finish() {
    auto& d = *impl_;
    if (!d.worker.joinable()) return;
    bool faulted;
    {
        std::scoped_lock lock(d.mutex);
        faulted = d.faulted || d.stop_reason;
    }
    if (!faulted) {
        d.worker.request_stop();
        d.wake();
    }
    d.worker.join();
    snapshot();
}

}  // namespace dodo
