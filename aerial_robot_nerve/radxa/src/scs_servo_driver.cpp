#include <radxa/scs_servo_driver.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <numeric>
#include <optional>
#include <system_error>
#include <utility>

namespace radxa
{
namespace
{
constexpr uint8_t kHeader = 0xff;
constexpr uint8_t kBroadcast = 0xfe;
constexpr uint8_t kPing = 0x01;
constexpr uint8_t kRead = 0x02;
constexpr uint8_t kWrite = 0x03;
constexpr uint8_t kSyncWrite = 0x83;
constexpr uint8_t kTorqueEnable = 40;
constexpr uint8_t kGoalPosition = 42;
constexpr uint8_t kPresentPosition = 56;
constexpr uint8_t kGoalBytes = 6;
constexpr std::size_t kMaxParameters = 2 + kServoCount * (1 + kGoalBytes);
constexpr int kMaxPosition = 1023;
constexpr float kNeutralAngle = 90.0F;
}  // namespace

ScsServoDriver::ScsServoDriver(Config config) : config_(std::move(config))
{
}

ScsServoDriver::~ScsServoDriver()
{
  stop();
}

bool ScsServoDriver::validConfig() const
{
  if (config_.device.empty() || config_.ids.empty() || config_.ids.size() > kServoCount ||
      config_.baud_rate < 38400 || config_.baud_rate > 500000 ||
      !std::isfinite(config_.counts_per_degree) || config_.counts_per_degree <= 0.0 ||
      !std::isfinite(config_.update_rate_hz) || config_.update_rate_hz < 1.0 ||
      config_.update_rate_hz > 1000.0 || config_.response_timeout_ms < 1 ||
      config_.response_timeout_ms > 100) {
    return false;
  }
  std::array<bool, kBroadcast> used_id{};
  for (std::size_t slot = 0; slot < config_.ids.size(); ++slot) {
    const int id = config_.ids[slot];
    const auto& calibration = config_.calibration[slot];
    if (id < 0 || id >= kBroadcast || used_id[id] ||
        (calibration.direction != 1 && calibration.direction != -1) ||
        calibration.min_count < 0 || calibration.max_count > kMaxPosition ||
        calibration.min_count >= calibration.max_count ||
        calibration.center_count < calibration.min_count ||
        calibration.center_count > calibration.max_count) {
      return false;
    }
    used_id[id] = true;
  }
  return true;
}

bool ScsServoDriver::start()
{
  if (worker_.joinable()) {
    return true;
  }
  if (!validConfig()) {
    std::cerr << "Invalid SCS0002 configuration: check device, baud rate, IDs, calibration and timing"
              << std::endl;
    return false;
  }
  if (!uart_.open(config_.device, static_cast<uint32_t>(config_.baud_rate))) {
    return false;
  }

  for (std::size_t slot = 0; slot < config_.ids.size(); ++slot) {
    const auto id = static_cast<uint8_t>(config_.ids[slot]);
    uint8_t status = 0;
    if (!sendPacket(id, kPing, nullptr, 0, nullptr, 0, &status) ||
        !setTorque(id, false) || !readPosition(slot)) {
      std::cerr << "SCS0002 failed to initialize servo ID " << config_.ids[slot] << std::endl;
      uart_.close();
      return false;
    }
    targets_[slot] = {states_[slot].angle_deg, false};
  }

  stopping_ = false;
  try {
    worker_ = std::thread(&ScsServoDriver::run, this);
  } catch (const std::system_error& error) {
    std::cerr << "Failed to start SCS0002 worker: " << error.what() << std::endl;
    uart_.close();
    return false;
  }
  return true;
}

void ScsServoDriver::stop()
{
  if (worker_.joinable()) {
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    wake_.notify_one();
    worker_.join();
  }
  uart_.close();
}

void ScsServoDriver::setTargets(const ServoTargets& targets)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  targets_ = targets;
}

ServoStates ScsServoDriver::states() const
{
  const std::lock_guard<std::mutex> lock(mutex_);
  auto states = states_;
  const auto now = Clock::now();
  const auto max_age = std::chrono::duration<double>(
      std::max(0.25, 2.0 * config_.ids.size() / config_.update_rate_hz));
  for (std::size_t slot = 0; slot < config_.ids.size(); ++slot) {
    states[slot].valid = states[slot].valid && now - last_feedback_[slot] <= max_age;
  }
  return states;
}

void ScsServoDriver::run()
{
  const auto period = std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(1.0 / config_.update_rate_hz));
  auto next_update = Clock::now();
  std::array<std::optional<bool>, kServoCount> torque_enabled;
  torque_enabled.fill(false);
  bool output_was_ok = true;
  std::size_t feedback_slot = 0;

  std::unique_lock<std::mutex> lock(mutex_);
  while (!wake_.wait_until(lock, next_update, [this] { return stopping_; })) {
    const auto targets = targets_;
    lock.unlock();

    bool output_ok = true;
    for (std::size_t slot = 0; slot < config_.ids.size(); ++slot) {
      if (torque_enabled[slot].value_or(true) && !targets[slot].enabled) {
        const bool disabled = setTorque(static_cast<uint8_t>(config_.ids[slot]), false);
        output_ok = disabled && output_ok;
        torque_enabled[slot] = disabled ? std::optional<bool>{false} : std::nullopt;
      }
    }
    // Stage the new goal before enabling torque, so the servo does not drive to an old goal.
    if (sendPositions(targets)) {
      for (std::size_t slot = 0; slot < config_.ids.size(); ++slot) {
        if (!torque_enabled[slot].value_or(false) && targets[slot].enabled) {
          const bool enabled = setTorque(static_cast<uint8_t>(config_.ids[slot]), true);
          output_ok = enabled && output_ok;
          torque_enabled[slot] = enabled ? std::optional<bool>{true} : std::nullopt;
        }
      }
    } else {
      output_ok = false;
    }
    if (!output_ok && output_was_ok) {
      std::cerr << "Failed to update one or more SCS0002 servo outputs" << std::endl;
    }
    output_was_ok = output_ok;

    readPosition(feedback_slot);
    feedback_slot = (feedback_slot + 1) % config_.ids.size();
    lock.lock();
    const auto now = Clock::now();
    next_update += period;
    if (next_update <= now) {
      next_update = now + period;
    }
  }
  lock.unlock();

  for (int id : config_.ids) {
    if (!setTorque(static_cast<uint8_t>(id), false)) {
      std::cerr << "SCS0002 could not confirm torque off for servo ID " << id << std::endl;
    }
  }
}

bool ScsServoDriver::sendPositions(const ServoTargets& targets)
{
  std::array<uint8_t, kMaxParameters> parameters{{kGoalPosition, kGoalBytes}};
  std::size_t count = 2;
  for (std::size_t slot = 0; slot < config_.ids.size(); ++slot) {
    if (!targets[slot].enabled) {
      continue;
    }
    const auto& calibration = config_.calibration[slot];
    const double position = calibration.center_count + calibration.direction *
        (targets[slot].angle_deg - kNeutralAngle) * config_.counts_per_degree;
    const auto goal = static_cast<uint16_t>(std::lround(std::clamp(
        position, static_cast<double>(calibration.min_count),
        static_cast<double>(calibration.max_count))));
    parameters[count] = static_cast<uint8_t>(config_.ids[slot]);
    // SCSCL encodes position, time and speed most significant byte first.
    parameters[count + 1] = static_cast<uint8_t>(goal >> 8);
    parameters[count + 2] = static_cast<uint8_t>(goal);
    count += 1 + kGoalBytes;
  }
  return count == 2 || sendPacket(kBroadcast, kSyncWrite, parameters.data(), count);
}

bool ScsServoDriver::setTorque(uint8_t id, bool enabled)
{
  const std::array<uint8_t, 2> write{{kTorqueEnable, static_cast<uint8_t>(enabled)}};
  const std::array<uint8_t, 2> read{{kTorqueEnable, 1}};
  uint8_t actual = 0;
  uint8_t status = 0;
  if (!sendPacket(id, kWrite, write.data(), write.size())) {
    return false;
  }
  // Give a write acknowledgment time to clear the half-duplex bus before the readback.
  const auto deadline = Clock::now() + std::chrono::milliseconds(config_.response_timeout_ms);
  readStatus(id, nullptr, 0, status, deadline);
  return sendPacket(id, kRead, read.data(), read.size(), &actual, 1, &status) &&
         actual == write[1];
}

bool ScsServoDriver::readPosition(std::size_t slot)
{
  const std::array<uint8_t, 2> parameters{{kPresentPosition, 2}};
  std::array<uint8_t, 2> reply{};
  uint8_t status = 0;
  if (!sendPacket(static_cast<uint8_t>(config_.ids[slot]), kRead, parameters.data(),
                  parameters.size(), reply.data(), reply.size(), &status)) {
    return false;
  }
  const int position = (static_cast<int>(reply[0]) << 8) | reply[1];
  if (position > kMaxPosition) {
    return false;
  }
  const auto& calibration = config_.calibration[slot];
  const float angle = static_cast<float>(kNeutralAngle + calibration.direction *
      (position - calibration.center_count) / config_.counts_per_degree);
  if (!std::isfinite(angle)) {
    return false;
  }
  const std::lock_guard<std::mutex> lock(mutex_);
  states_[slot] = {angle, status, true};
  last_feedback_[slot] = Clock::now();
  return true;
}

bool ScsServoDriver::sendPacket(uint8_t id, uint8_t instruction, const uint8_t* parameters,
                                std::size_t count, uint8_t* reply,
                                std::size_t reply_count, uint8_t* status)
{
  std::array<uint8_t, kMaxParameters + 6> packet{{
      kHeader, kHeader, id, static_cast<uint8_t>(count + 2), instruction}};
  if (count != 0) {
    std::copy_n(parameters, count, packet.begin() + 5);
  }
  const auto checksum = packet.begin() + 5 + count;
  *checksum = static_cast<uint8_t>(~std::accumulate(packet.begin() + 2, checksum, 0));
  if (!uart_.send(packet.data(), count + 6)) {
    return false;
  }

  const auto deadline = Clock::now() + std::chrono::milliseconds(config_.response_timeout_ms);
  if (config_.rx_echo) {
    for (auto it = packet.begin(); it != checksum + 1; ++it) {
      uint8_t byte = 0;
      if (!uart_.readByte(byte, deadline) || byte != *it) {
        return false;
      }
    }
  }
  return status == nullptr || readStatus(id, reply, reply_count, *status, deadline);
}

bool ScsServoDriver::readStatus(uint8_t id, uint8_t* reply, std::size_t count,
                                uint8_t& status, Clock::time_point deadline)
{
  unsigned int headers = 0;
  uint8_t byte = 0;
  while (uart_.readByte(byte, deadline)) {
    if (byte == kHeader) {
      headers = std::min(headers + 1, 2U);
      continue;
    }
    const bool has_header = headers == 2;
    headers = 0;
    if (!has_header) {
      continue;
    }

    const uint8_t responder = byte;
    uint8_t length = 0;
    if (!uart_.readByte(length, deadline)) {
      return false;
    }
    if (length < 2) {
      continue;
    }
    std::array<uint8_t, 255> body;
    for (std::size_t index = 0; index < length; ++index) {
      if (!uart_.readByte(body[index], deadline)) {
        return false;
      }
    }
    const auto sum = std::accumulate(body.begin(), body.begin() + length, responder + length);
    if (responder == id && length == count + 2 && (sum & 0xff) == 0xff) {
      status = body[0];
      if (count != 0) {
        std::copy_n(body.begin() + 1, count, reply);
      }
      return true;
    }
  }
  return false;
}

}  // namespace radxa
