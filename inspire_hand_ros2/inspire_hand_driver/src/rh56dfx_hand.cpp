#include "rh56dfx_hand.hpp"
#include "inspire_hand_driver/deactivation.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <numeric>
#include <stdexcept>
#include <system_error>
#include <utility>

namespace inspire_hand_driver
{
namespace
{
constexpr uint8_t kRead = 0x11, kWrite = 0x12;
constexpr uint16_t kPosition = 0x060a, kTarget = 0x05ce, kClear = 0x03ec, kCalibrate = 0x03f1;
constexpr uint16_t kForceSet = 0x05da, kForceAct = 0x062e;
constexpr double kNewtonPerGramForce = 0.00980665;
// The completion frame can arrive over 14 seconds after the calibration command.
constexpr int kCalibrationTimeoutMs = 20000;
constexpr std::array<const char*, 6> kChannels{"pinky", "ring",  "middle",
                                               "index", "thumb", "thumb_rotation"};
constexpr size_t kThumbRotation = 5;

bool device_missing(int error)
{
  return error == ENOENT || error == ENODEV || error == ENXIO || error == EIO;
}

bool serial_transport_failure(int error)
{
  return device_missing(error) || error == ETIMEDOUT || error == ESHUTDOWN ||
         error == EPROTO || error == EILSEQ || error == EPIPE || error == EREMOTEIO;
}

bool hung_up(int fd)
{
  pollfd event{fd, 0, 0};
  return poll(&event, 1, 0) > 0 && (event.revents & (POLLERR | POLLHUP | POLLNVAL));
}

void transfer(int fd, uint8_t* buf, size_t size, bool writing, int timeout_ms,
              const std::atomic<bool>* cancel = nullptr)
{
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (size) {
    auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
                    end - std::chrono::steady_clock::now())
                    .count();
    pollfd event{fd, static_cast<short>(writing ? POLLOUT : POLLIN), 0};
    if (left <= 0)
      throw std::runtime_error("Serial timeout");
    if (cancel && cancel->load())
      throw std::runtime_error("Hand deactivated during calibration");
    int ready =
        poll(&event, 1, cancel ? std::min(20, static_cast<int>(left)) : static_cast<int>(left));
    if (cancel && ready == 0)
      continue;
    if (ready < 0 && errno == EINTR)
      continue;
    if (ready <= 0 || !(event.revents & event.events))
      throw std::runtime_error("Serial timeout or disconnect");
    ssize_t count = writing ? ::write(fd, buf, size) : ::read(fd, buf, size);
    if (count < 0 && (errno == EINTR || errno == EAGAIN))
      continue;
    if (count <= 0)
      throw std::runtime_error("Serial transfer failed");
    buf += count;
    size -= count;
  }
}

uint8_t checksum(const std::vector<uint8_t>& frame)
{
  return std::accumulate(frame.begin() + 2, frame.end() - 1, uint8_t{0});
}
} // namespace

RH56DFXHand::RH56DFXHand(const std::string& device, int baudrate, int hand_id,
                         bool exit_on_disconnect)
: hand_id_(hand_id), exit_on_disconnect_(exit_on_disconnect)
{
  if (hand_id < 1 || hand_id > 254)
    throw std::invalid_argument("hand_id must be between 1 and 254");
  speed_t speed;
  switch (baudrate) {
  case 115200:
    speed = B115200;
    break;
  case 57600:
    speed = B57600;
    break;
  case 19200:
    speed = B19200;
    break;
  default:
    throw std::invalid_argument("baudrate must be 115200, 57600 or 19200");
  }
  auto offline = [&](const std::string& reason) {
    offline_reason_ = device + ": " + reason;
    positions_.fill(1.0);
  };
  auto close_port = [&] {
    close(fd_);
    fd_ = -1;
  };
  auto handle_error = [&](int error) {
    if (error == ENOENT || error == ENOTDIR)
      offline("device path not found");
    else if (error == EISDIR)
      offline("not a character device");
    else if (device_missing(error))
      offline("device unavailable");
    else
      throw std::system_error(error, std::generic_category(), device);
  };
  auto handle_termios_error = [&](int error, const char* operation) {
    if (exit_on_disconnect_ || !serial_transport_failure(error) || hung_up(fd_))
      throw std::system_error(error, std::generic_category(), device + ": " + operation);
    offline("initial serial setup failed at " + std::string(operation) + ": " +
            std::generic_category().message(error));
    close_port();
  };

  struct stat status
  {
  };

  // Follow udev symlinks, but do not open a directory or other non-device path.
  if (stat(device.c_str(), &status) < 0) {
    handle_error(errno);
    return;
  }
  if (!S_ISCHR(status.st_mode)) {
    offline("not a character device");
    return;
  }
  fd_ = open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    handle_error(errno);
    return;
  }
  try {
    // The path may have been replaced between stat() and open().
    if (fstat(fd_, &status) < 0)
      throw std::system_error(errno, std::generic_category(), device);
    if (!S_ISCHR(status.st_mode)) {
      close_port();
      offline("not a character device");
      return;
    }
    termios settings{};
    if (flock(fd_, LOCK_EX | LOCK_NB))
      throw std::system_error(errno, std::generic_category(), device);
    if (tcgetattr(fd_, &settings)) {
      handle_termios_error(errno, "tcgetattr");
      return;
    }
    cfmakeraw(&settings);
    settings.c_cflag &= ~(CSTOPB | CRTSCTS);
    settings.c_cflag |= CLOCAL | CREAD;
    if (cfsetspeed(&settings, speed))
      throw std::system_error(errno, std::generic_category(), device);
    if (tcsetattr(fd_, TCSANOW, &settings)) {
      handle_termios_error(errno, "tcsetattr");
      return;
    }
    try {
      maintenance(Operation::ClearError);
      positions_ = read_positions();
    } catch (const std::runtime_error& e) {
      if (exit_on_disconnect_ || hung_up(fd_))
        throw;
      offline("initial serial communication failed (baudrate " + std::to_string(baudrate) +
              ", hand ID " + std::to_string(hand_id) + "): " + e.what());
      close_port();
    }
  } catch (const std::exception&) {
    const bool unplugged = hung_up(fd_);
    close_port();
    if (unplugged) {
      offline("device disconnected during initialization");
      return;
    }
    throw;
  }
}

RH56DFXHand::~RH56DFXHand()
{
  stop();
  if (fd_ >= 0)
    close(fd_);
}

void RH56DFXHand::send(uint8_t op, uint16_t address, const std::vector<uint8_t>& data)
{
  std::vector<uint8_t> frame{0xeb,
                             0x90,
                             static_cast<uint8_t>(hand_id_),
                             static_cast<uint8_t>(3 + data.size()),
                             op,
                             static_cast<uint8_t>(address),
                             static_cast<uint8_t>(address >> 8)};
  frame.insert(frame.end(), data.begin(), data.end());
  frame.push_back(0);
  frame.back() = checksum(frame);
  if (tcflush(fd_, TCIFLUSH))
    throw std::runtime_error("Serial flush failed");
  transfer(fd_, frame.data(), frame.size(), true, 100);
}

std::vector<uint8_t> RH56DFXHand::reply(uint8_t op, uint16_t address, size_t size, int timeout_ms,
                                        const std::atomic<bool>* cancel)
{
  std::vector<uint8_t> frame(size + 8);
  transfer(fd_, frame.data(), frame.size(), false, timeout_ms, cancel);
  if (frame[0] != 0x90 || frame[1] != 0xeb || frame[2] != hand_id_ || frame[3] != size + 3 ||
      frame[4] != op || frame[5] != (address & 255) || frame[6] != (address >> 8) ||
      frame.back() != checksum(frame) || (op == kWrite && frame[7] != 1))
    throw std::runtime_error("Invalid RH56DFX response for register " + std::to_string(address));
  return frame;
}

RH56DFXHand::Positions RH56DFXHand::read_positions()
{
  send(kRead, kPosition, {12});
  auto frame = reply(kRead, kPosition, 12);
  Positions result{};
  for (size_t i = 0; i < result.size(); ++i) {
    unsigned value = frame[7 + 2 * i] | (frame[8 + 2 * i] << 8);
    if (value > 1000)
      throw std::runtime_error("Invalid RH56DFX position");
    result[i] = value / 1000.0;
  }
  return result;
}

void RH56DFXHand::send_positions(const Positions& target)
{
  std::vector<uint8_t> data;
  for (double q : target) {
    auto raw = static_cast<uint16_t>(std::lround(std::clamp(q, 0.0, 1.0) * 1000));
    data.push_back(raw & 255);
    data.push_back(raw >> 8);
  }
  send(kWrite, kTarget, data);
  reply(kWrite, kTarget, 1);
}

void RH56DFXHand::maintenance(Operation op)
{
  const auto address = op == Operation::Calibrate ? kCalibrate : kClear;
  if (op == Operation::Calibrate)
    calibration_unconfirmed_ = true;
  send(kWrite, address, {1});
  reply(kWrite, address, 1);
  // RH56 series manual, example 5: calibration finishes with a status frame.
  if (op == Operation::Calibrate) {
    if (reply(kRead, 0x0002, 1, kCalibrationTimeoutMs, &stopping_)[7] != 0)
      throw std::runtime_error("Force sensor calibration failed");
    calibration_unconfirmed_ = false;
  }
}

void RH56DFXHand::set_force(const SetForce::Goal& goal)
{
  std::vector<uint8_t> data;
  for (double force : goal.thresholds) {
    const auto raw = static_cast<uint16_t>(std::lround(force / kNewtonPerGramForce));
    data.push_back(raw & 255);
    data.push_back(raw >> 8);
  }
  send(kWrite, kForceSet, data);
  reply(kWrite, kForceSet, 1);
}

void RH56DFXHand::publish_forces()
{
  send(kRead, kForceAct, {12});
  const auto frame = reply(kRead, kForceAct, 12);
  auto newtons = [&frame](size_t i) {
    const int raw = frame[7 + 2 * i] | (frame[8 + 2 * i] << 8);
    return (raw >= 0x8000 ? raw - 0x10000 : raw) * kNewtonPerGramForce;
  };
  Wrench msg;
  msg.header.stamp = ros_clock_->now();
  for (size_t i = 0; i < wrench_pubs_.size(); ++i) {
    msg.header.frame_id = wrench_frames_[i];
    const double force_on_finger = -newtons(i);
    msg.wrench.force.z = i == kThumbRotation ? 0.0 : force_on_finger;
    msg.wrench.force.x = i == kThumbRotation ? force_on_finger : 0.0;
    wrench_pubs_[i]->publish(msg);
  }
}

template <typename A, typename Validate, typename Execute>
typename rclcpp_action::Server<A>::SharedPtr
RH56DFXHand::add_action(const rclcpp::Node::SharedPtr& node, const std::string& name,
                        Validate validate, Execute execute)
{
  using Goal = rclcpp_action::ServerGoalHandle<A>;
  std::weak_ptr<RH56DFXHand> weak = shared_from_this();
  return rclcpp_action::create_server<A>(
      node, name,
      [weak, validate](const rclcpp_action::GoalUUID&,
                       std::shared_ptr<const typename A::Goal> goal) {
        if (auto self = weak.lock()) {
          std::lock_guard lock(self->mutex_);
          if (!self->busy_ && !self->stopping_ && validate(*goal)) {
            self->busy_ = true;
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
          }
        }
        return rclcpp_action::GoalResponse::REJECT;
      },
      [](std::shared_ptr<Goal>) { return rclcpp_action::CancelResponse::REJECT; },
      [weak, execute](std::shared_ptr<Goal> goal) {
        if (auto self = weak.lock()) {
          std::lock_guard lock(self->mutex_);
          if (!self->stopping_) {
            self->request_ = [goal, execute](bool stopping) {
              auto result = std::make_shared<typename A::Result>();
              try {
                if (stopping)
                  throw std::runtime_error("Hand deactivated");
                execute(*goal->get_goal());
              } catch (const std::exception& e) {
                result->message = e.what();
                goal->abort(result);
                return;
              }
              result->message = "Completed";
              goal->succeed(result);
            };
            self->wake_.notify_one();
            return;
          }
        }
        auto result = std::make_shared<typename A::Result>();
        result->message = "Hand deactivated";
        goal->abort(result);
      });
}

void RH56DFXHand::start(const rclcpp::Node::SharedPtr& node, const std::string& action_prefix,
                        const std::string& frame_prefix)
{
  logger_ = node->get_logger();
  stopping_ = fd_ < 0;
  ros_clock_ = node->get_clock();
  for (size_t i = 0; i < wrench_pubs_.size(); ++i) {
    wrench_frames_[i] = frame_prefix + (i == kThumbRotation ? "thumb" : kChannels[i]) + "_pad";
    wrench_pubs_[i] = node->create_publisher<Wrench>(action_prefix + kChannels[i] + "/wrench",
                                                     rclcpp::SensorDataQoS());
  }
  auto valid = [](const Action::Goal&) { return true; };
  servers_.push_back(
      add_action<Action>(node, action_prefix + "clear_error", valid,
                         [this](const Action::Goal&) { maintenance(Operation::ClearError); }));
  servers_.push_back(
      add_action<Action>(node, action_prefix + "calibrate", valid,
                         [this](const Action::Goal&) { maintenance(Operation::Calibrate); }));
  force_server_ = add_action<SetForce>(
      node, action_prefix + "set_force",
      [](const SetForce::Goal& g) {
        return std::all_of(g.thresholds.begin(), g.thresholds.end(),
                           [](double f) { return std::isfinite(f) && f >= 0 && f <= 9.80665; });
      },
      [this](const SetForce::Goal& g) { set_force(g); });
  if (!stopping_)
    worker_ = std::thread(&RH56DFXHand::run, this);
  else
    report_disconnect(offline_reason_);
}

void RH56DFXHand::report_disconnect(const std::string& reason)
{
  if (exit_on_disconnect_) {
    RCLCPP_ERROR(logger_, "%s; stopping the standalone controller manager.", reason.c_str());
    // Let the manager's signal handler shut down outside the serial worker,
    // which must be joinable from on_deactivate().
    std::raise(SIGTERM);
  } else {
    RCLCPP_ERROR(logger_, "%s; hand commands are disabled until reactivation.", reason.c_str());
  }
}

void RH56DFXHand::stop(const Positions* final_target)
{
  {
    std::lock_guard lock(mutex_);
    stopping_ = true;
  }
  wake_.notify_one();
  if (worker_.joinable())
    worker_.join();
  if (final_target && fd_ >= 0) {
    if (calibration_unconfirmed_) {
      RCLCPP_WARN(logger_, "Skipping shutdown motion: calibration unfinished.");
      return;
    }
    try {
      Positions open;
      open.fill(1.0);
      send_positions(open);
      std::this_thread::sleep_for(deactivation::open_dwell);
      send_positions(*final_target);
    } catch (const std::exception& e) {
      RCLCPP_WARN(logger_, "Stopping shutdown motion: %s", e.what());
    }
  }
}

RH56DFXHand::Positions RH56DFXHand::positions()
{
  std::lock_guard lock(mutex_);
  return positions_;
}

void RH56DFXHand::command(const Positions& target)
{
  std::lock_guard lock(mutex_);
  if (stopping_)
    return;
  target_ = target;
  pending_ = true;
}

void RH56DFXHand::run()
{
  std::unique_lock lock(mutex_);
  while (true) {
    auto request = std::exchange(request_, {});
    const bool stopping = stopping_;
    if (stopping && !request)
      break;
    const auto target = target_;
    const bool write_target = !request && std::exchange(pending_, false);
    lock.unlock();
    try {
      if (request)
        request(stopping);
      if (!stopping_) {
        if (write_target)
          send_positions(target);
        auto sample = read_positions();
        {
          std::lock_guard guard(mutex_);
          positions_ = sample;
        }
        publish_forces();
      }
    } catch (const std::exception& e) {
      RCLCPP_ERROR_THROTTLE(logger_, clock_, 2000, "%s", e.what());
    }
    lock.lock();
    if (fd_ >= 0 && hung_up(fd_)) {
      close(fd_);
      fd_ = -1;
      if (!stopping_.exchange(true))
        report_disconnect("Hand disconnected");
    }
    if (request)
      busy_ = false;
    wake_.wait_for(lock, std::chrono::milliseconds(10), [this] { return stopping_ || request_; });
  }
}

} // namespace inspire_hand_driver
