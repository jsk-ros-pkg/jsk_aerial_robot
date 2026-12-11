#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace radxa
{

struct ImuSample
{
  std::array<float, 3> acc_mps2{{0.0F, 0.0F, 0.0F}};
  std::array<float, 3> gyro_radps{{0.0F, 0.0F, 0.0F}};
  std::array<float, 3> mag_tesla{{0.0F, 0.0F, 0.0F}};
  float temperature_c{0.0F};
};

constexpr std::size_t kServoCount = 4;

struct ServoTarget
{
  float angle_deg{90.0F};
  bool enabled{false};
};

struct ServoFeedback
{
  float angle_deg{90.0F};
  uint8_t error{0};
  bool valid{false};
};

using ServoTargets = std::array<ServoTarget, kServoCount>;
using ServoStates = std::array<ServoFeedback, kServoCount>;

class BoardIo
{
public:
  virtual ~BoardIo() = default;

  virtual bool init() = 0;
  virtual bool readImu(ImuSample& sample) = 0;
  virtual bool readBatteryVoltage(float& voltage) = 0;

  // DShot motors use Spinal's normalized throttle range.
  virtual bool setMotorOutputs(const float* values, std::size_t count,
                               bool dshot_enabled) = 0;
  virtual bool setServoTargets(const ServoTargets& targets) = 0;
  virtual ServoStates servoStates() const = 0;
  virtual void stopOutputs() = 0;
};

}  // namespace radxa
