#include <set>
#include <vector>
#include <stdexcept>
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <exception>
#include <fcntl.h>
#include <memory>
#include <sstream>
#include <string>
#include <termios.h>
#include <unordered_map>
#include <unistd.h>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

speed_t baudToTermios(int baud_rate)
{
  switch (baud_rate) {
    case 9600:
      return B9600;
    case 19200:
      return B19200;
    case 38400:
      return B38400;
    case 57600:
      return B57600;
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    case 460800:
      return B460800;
    case 500000:
      return B500000;
    case 921600:
      return B921600;
    case 1000000:
      return B1000000;
    default:
      return B115200;
  }
}

struct ServoState
{
  int32_t position = 0;
  int32_t speed = 0;
  double voltage = 0.0;
  double temperature = 0.0;
  bool moving = false;
  bool valid = false;
};

class SerialPort
{
public:
  ~SerialPort()
  {
    close();
  }

  bool openPort(const std::string & device, int baud_rate)
  {
    close();

    fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      error_ = std::strerror(errno);
      return false;
    }

    termios options{};
    if (tcgetattr(fd_, &options) != 0) {
      error_ = std::strerror(errno);
      close();
      return false;
    }

    cfmakeraw(&options);
    const speed_t baud = baudToTermios(baud_rate);
    cfsetispeed(&options, baud);
    cfsetospeed(&options, baud);

    options.c_cflag |= static_cast<tcflag_t>(CLOCAL | CREAD);
    options.c_cflag &= static_cast<tcflag_t>(~CRTSCTS);
    options.c_cflag &= static_cast<tcflag_t>(~CSTOPB);
    options.c_cflag &= static_cast<tcflag_t>(~PARENB);
    options.c_cflag &= static_cast<tcflag_t>(~CSIZE);
    options.c_cflag |= CS8;
    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 0;

    if (tcsetattr(fd_, TCSANOW, &options) != 0) {
      error_ = std::strerror(errno);
      close();
      return false;
    }

    tcflush(fd_, TCIOFLUSH);
    return true;
  }

  bool isOpen() const
  {
    return fd_ >= 0;
  }

  void close()
  {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  bool writeLine(const std::string & line)
  {
    if (fd_ < 0) {
      error_ = "serial port is not open";
      return false;
    }

    std::string data = line;
    data.push_back('\n');

    const char * buffer = data.data();
    size_t remaining = data.size();
    while (remaining > 0) {
      const ssize_t written = ::write(fd_, buffer, remaining);
      if (written < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
          close();
          return false;
        }
        error_ = std::strerror(errno);
        return false;
      }
      buffer += written;
      remaining -= static_cast<size_t>(written);
    }

    return true;
  }

  bool readLine(std::string & line)
  {
    line.clear();

    if (fd_ < 0) {
      return false;
    }

    char buffer[128];
    for (int i = 0; i < 16; ++i) {
      const ssize_t received = ::read(fd_, buffer, sizeof(buffer));
      if (received > 0) {
        if (rx_buffer_.size() > 8192) {rx_buffer_.clear();}
        rx_buffer_.append(buffer, static_cast<size_t>(received));
      } else if (received < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
        error_ = std::strerror(errno);
        return false;
      } else {
        break;
      }
    }

    const auto newline = rx_buffer_.find('\n');
    if (newline == std::string::npos) {
      return false;
    }

    line = rx_buffer_.substr(0, newline);
    rx_buffer_.erase(0, newline + 1);
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    return true;
  }

  const std::string & error() const
  {
    return error_;
  }

private:
  int fd_ = -1;
  std::string rx_buffer_;
  std::string error_;
};
}  // namespace

class SmsStsOneJointNode : public rclcpp::Node
{
public:
  SmsStsOneJointNode()
  : Node("sms_sts_one_joint_node")
  {
    serial_port_name_ = declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
    baud_rate_ = declare_parameter<int>("baud_rate", 115200);
    const auto id = declare_parameter<int>("servo_id", 1);
    const auto joint = declare_parameter<std::string>("joint_name", "wheel_joint");
    const auto topic = declare_parameter<std::string>("command_topic", "servo/command");
    const auto group_velocity_topic = declare_parameter<std::string>(
      "group_velocity_topic", "servos/velocities");
    const auto ids = declare_parameter<std::vector<int64_t>>("servo_ids", {id});
    const auto names = declare_parameter<std::vector<std::string>>("joint_names", {joint});
    const auto prefixes = declare_parameter<std::vector<std::string>>("topic_prefixes", {"servo"});
    const double scale = declare_parameter<double>("raw_ticks_per_rad", -4095.0 / kTwoPi);
    const auto scales = declare_parameter<std::vector<double>>(
      "ticks_per_rad", std::vector<double>(ids.size(), scale));
    const auto rate = declare_parameter<double>("update_rate_hz", 100.0);
    const int timeout = declare_parameter<int>("state_request_timeout_ms", 100);
    if (ids.empty() || names.size() != ids.size() || prefixes.size() != ids.size() ||
      scales.size() != ids.size() || !std::isfinite(rate) || rate < 1 || rate > 500 || timeout <= 0)
    {
      throw std::invalid_argument("Invalid actuator inventory or polling parameters");
    }
    timeout_ = std::chrono::milliseconds(timeout);
    read_command_ = declare_parameter<std::string>("read_command", "READ");
    position_command_ = declare_parameter<std::string>("position_command", "MOVE");
    min_position_rad_ = declare_parameter<double>("min_position_rad", -kPi);
    max_position_rad_ = declare_parameter<double>("max_position_rad", kPi);
    raw_min_ = declare_parameter<int>("raw_min", 0);
    raw_max_ = declare_parameter<int>("raw_max", 4095);
    raw_center_ = declare_parameter<int>("raw_center", 2048);
    command_speed_ = declare_parameter<int>("command_speed", 1500);
    command_acceleration_ = declare_parameter<int>("command_acceleration", 50);
    if (min_position_rad_ > max_position_rad_ || raw_min_ > raw_max_ ||
      command_acceleration_ < 0 || command_acceleration_ > 255)
    {
      throw std::invalid_argument("Invalid command limits");
    }
    joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>(
      declare_parameter<std::string>("joint_states_topic", "joint_states"), 10);
    std::set<std::string> topics;
    if (ids.size() > 1) {
      group_velocity_subscription_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        group_velocity_topic, rclcpp::QoS(1).durability_volatile(),
        [this](const std_msgs::msg::Float64MultiArray & msg) {groupVelocity(msg);});
    }
    for (size_t i = 0; i < ids.size(); ++i) {
      if (ids[i] < 1 || ids[i] > 253 || names[i].empty() || prefixes[i].empty() ||
        !std::isfinite(scales[i]) || scales[i] == 0 ||
        std::find(ids.begin(), ids.begin() + i, ids[i]) != ids.begin() + i ||
        std::find(names.begin(), names.begin() + i, names[i]) != names.begin() + i)
      {
        throw std::invalid_argument("Invalid servo ID, joint name or conversion");
      }
      drives_.push_back({static_cast<int>(ids[i]), names[i], scales[i]});
      for (bool velocity : {false, true}) {
        const auto channel = velocity ? prefixes[i] + "/speed" :
          (ids.size() == 1 ? topic : prefixes[i] + "/command");
        auto sub = create_subscription<std_msgs::msg::Float64>(
          channel, rclcpp::QoS(1).durability_volatile(),
          [this, i, velocity](const std_msgs::msg::Float64 & msg) {
            command(drives_[i], velocity, msg.data);
          });
        if (!topics.insert(sub->get_topic_name()).second) {
          throw std::invalid_argument("Duplicate servo command topic");
        }
        subscriptions_.push_back(sub);
      }
    }
    openSerialPort();
    timer_ = create_wall_timer(
      std::chrono::nanoseconds(static_cast<int64_t>(1e9 / rate)), [this]() {update();});
  }

private:
  struct Drive
  {
    int id;
    std::string joint;
    double ticks;
    ServoState state{};
  };
  using Clock = std::chrono::steady_clock;

  void command(const Drive & drive, bool velocity, double value)
  {
    if (!serial_.isOpen()) {return;}
    if (velocity && group_pending_) {
      RCLCPP_WARN(get_logger(), "Ignoring individual velocity while grouped command is pending");
      return;
    }
    if (velocity && grouped_control_active_) {
      RCLCPP_WARN(get_logger(), "Individual velocity command takes control from grouped input");
      grouped_control_active_ = false;
    }
    std::ostringstream line;
    if (velocity) {
      // Forward only fresh publications. Never replay a speed after publisher loss.
      double raw = value * drive.ticks;
      if (!std::isfinite(raw) || std::abs(raw) > 3400) {
        RCLCPP_WARN(get_logger(), "Invalid speed for ID %d, sending zero", drive.id);
        raw = 0;
      }
      line << "SPEED " << drive.id << ' ' << std::lround(raw);
    } else {
      if (!std::isfinite(value)) {return;}
      const double raw = raw_center_ +
        std::clamp(value, min_position_rad_, max_position_rad_) * drive.ticks;
      line << position_command_ << ' ' << drive.id << ' '
           << std::lround(std::clamp<double>(raw, raw_min_, raw_max_)) << ' ' << command_speed_;
    }
    line << ' ' << command_acceleration_;
    if (!serial_.writeLine(line.str())) {
      RCLCPP_ERROR(get_logger(), "Command write failed for ID %d", drive.id);
    }
  }

  void update()
  {
    if (!serial_.isOpen()) {return;}
    if (group_pending_ && Clock::now() - group_started_ >= timeout_) {
      group_pending_ = false;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Grouped command timeout");
    }
    if (pending_ && Clock::now() - started_ >= timeout_) {
      pending_ = false;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Feedback timeout");
    }
    std::string line;
    for (int count = 0; count < 64 && serial_.readLine(line); ++count) {
      if (group_pending_) {
        const auto ack = "ACK " + group_sequence_ + " applied";
        if (line == ack) {
          group_pending_ = false;
          continue;
        }
        if (line.rfind("ERROR " + group_sequence_ + " ", 0) == 0) {
          group_pending_ = false;
          RCLCPP_ERROR(get_logger(), "Grouped command rejected: %s", line.c_str());
          continue;
        }
      }
      if (line.rfind("WATCHDOG", 0) == 0 || line.rfind("ERROR", 0) == 0 ||
        line == "Write success: 0" || line == "Set success: 0" || line == "Mode success: 0")
      {
        RCLCPP_WARN(get_logger(), "%s", line.c_str());
      }
      if (!pending_) {continue;}
      if (batch()) {
        if (line == "STATES " + sequence_) {
          in_batch_ = true;
          received_.clear();
          continue;
        }
        if (!in_batch_) {continue;}
        if (line == "END_STATES " + sequence_) {
          if (received_.size() == drives_.size()) {publish();}
          pending_ = false;
          continue;
        }
        if (line.rfind("STATES ", 0) == 0 || line.rfind("END_STATES ", 0) == 0) {
          in_batch_ = false;
          continue;
        }
      }
      std::istringstream stream(line);
      std::string tag;
      int id;
      if (!(stream >> tag >> id) || tag != "STATE") {continue;}
      for (auto & drive : drives_) {
        if (drive.id != id) {continue;}
        ServoState state;
        if (!parseStateLine(line, id, state) || !received_.insert(id).second) {
          pending_ = false;
          break;
        }
        drive.state = state;
        if (!batch()) {
          publish();
          pending_ = false;
        }
        break;
      }
    }
    if (!pending_) {
      received_.clear();
      in_batch_ = false;
      sequence_ = std::to_string(++counter_);
      started_ = Clock::now();
      pending_ = serial_.writeLine(batch() ? "GET_STATES " + sequence_ :
          read_command_ + " " + std::to_string(drives_.front().id));
    }
  }

  void groupVelocity(const std_msgs::msg::Float64MultiArray & msg)
  {
    if (!serial_.isOpen()) {return;}
    if (group_pending_) {
      RCLCPP_WARN(get_logger(), "Previous grouped command is still awaiting acknowledgement");
      return;
    }
    if (!grouped_control_active_) {
      RCLCPP_INFO(get_logger(), "Grouped velocity input takes control from individual inputs");
    }
    if (msg.data.size() != drives_.size()) {
      RCLCPP_WARN(
        get_logger(), "Expected %zu grouped velocities, received %zu",
        drives_.size(), msg.data.size());
      return;
    }

    std::ostringstream line;
    const auto sequence = ++counter_;
    line << "SET_VELOCITIES " << drives_.size();
    for (size_t i = 0; i < drives_.size(); ++i) {
      const double raw = msg.data[i] * drives_[i].ticks;
      if (!std::isfinite(raw) || std::abs(raw) > 3400.0) {
        RCLCPP_WARN(get_logger(), "Invalid grouped speed for ID %d", drives_[i].id);
        return;
      }
      line << ' ' << drives_[i].id << ' ' << std::lround(raw);
    }
    line << ' ' << sequence;
    if (!serial_.writeLine(line.str())) {
      RCLCPP_ERROR(get_logger(), "Grouped velocity command write failed");
      return;
    }
    group_sequence_ = std::to_string(sequence);
    group_started_ = Clock::now();
    group_pending_ = true;
    grouped_control_active_ = true;
  }

  bool batch() const {return drives_.size() > 1;}

  void openSerialPort()
  {
    if (!serial_.openPort(serial_port_name_, baud_rate_)) {
      RCLCPP_ERROR(
        get_logger(),
        "Failed to open %s at %d baud: %s",
        serial_port_name_.c_str(),
        baud_rate_,
        serial_.error().c_str());
      return;
    }

    RCLCPP_INFO(
      get_logger(),
      "Connected to ESP32 SMS/STS bridge on %s at %d baud",
      serial_port_name_.c_str(),
      baud_rate_);
  }

  bool parseStateLine(const std::string & line, int expected, ServoState & state) const
  {
    std::istringstream stream(line);
    std::string tag;
    int id = 0;

    stream >> tag;
    if (tag != "STATE") {
      return false;
    }

    stream >> id;
    if (!stream || id != expected) {
      return false;
    }

    std::string next_token;
    stream >> next_token;
    if (!stream) {
      return false;
    }

    if (next_token.find('=') != std::string::npos) {
      return parseKeyValueStateFields(stream, next_token, state);
    }

    int moving = 0;
    std::istringstream positional_stream(next_token);
    positional_stream >> state.position;
    stream >> state.speed
           >> state.voltage
           >> state.temperature
           >> moving;

    if (!positional_stream || !stream) {
      return false;
    }

    state.moving = moving != 0;
    state.valid = true;
    return true;
  }

  bool parseKeyValueStateFields(
    std::istringstream & stream,
    const std::string & first_field,
    ServoState & state) const
  {
    std::unordered_map<std::string, std::string> fields;
    std::string token = first_field;

    do {
      const auto separator = token.find('=');
      if (separator != std::string::npos && separator + 1 < token.size()) {
        fields[token.substr(0, separator)] = token.substr(separator + 1);
      }
    } while (stream >> token);

    const auto position = fields.find("position");
    const auto speed = fields.find("speed");
    if (position == fields.end() || speed == fields.end()) {
      return false;
    }

    try {
      state.position = std::stoi(position->second);
      state.speed = std::stoi(speed->second);

      if (const auto voltage = fields.find("voltage"); voltage != fields.end()) {
        state.voltage = std::stod(voltage->second);
      }
      if (const auto temperature = fields.find("temperature"); temperature != fields.end()) {
        state.temperature = std::stod(temperature->second);
      }
      if (const auto moving = fields.find("moving"); moving != fields.end()) {
        state.moving = std::stoi(moving->second) != 0;
      }
      if (const auto valid = fields.find("valid"); valid != fields.end()) {
        state.valid = std::stoi(valid->second) != 0;
      } else {
        state.valid = true;
      }
    } catch (const std::exception &) {
      return false;
    }

    return state.valid && (!fields.count("reachable") || fields.at("reachable") == "1");
  }

  void publish()
  {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = now();
    for (const auto & drive : drives_) {
      msg.name.push_back(drive.joint);
      msg.position.push_back((double(drive.state.position) - raw_center_) / drive.ticks);
      msg.velocity.push_back(drive.state.speed / drive.ticks);
    }
    joint_state_pub_->publish(msg);
  }

  std::vector<Drive> drives_;
  std::vector<rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr> subscriptions_;
  std::set<int> received_;
  std::chrono::milliseconds timeout_{100};
  Clock::time_point started_{};
  bool pending_ = false;
  bool group_pending_ = false;
  bool grouped_control_active_ = false;
  bool in_batch_ = false;
  uint32_t counter_ = 0;
  std::string sequence_;
  std::string group_sequence_;
  Clock::time_point group_started_{};
  SerialPort serial_;

  std::string serial_port_name_;
  int baud_rate_ = 115200;
  std::string read_command_;
  std::string position_command_;
  double min_position_rad_ = -kPi;
  double max_position_rad_ = kPi;
  int32_t raw_min_ = 0;
  int32_t raw_max_ = 4095;
  int32_t raw_center_ = 2048;
  int command_speed_ = 1500;
  int command_acceleration_ = 50;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr
    group_velocity_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SmsStsOneJointNode>());
  rclcpp::shutdown();
  return 0;
}
