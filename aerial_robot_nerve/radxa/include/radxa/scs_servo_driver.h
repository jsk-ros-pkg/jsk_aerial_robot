#pragma once

#include <array>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <radxa/board_io.h>
#include <radxa/uart_driver.h>

namespace radxa
{

class ScsServoDriver
{
public:
  struct Calibration
  {
    int center_count{511};
    int direction{1};
    int min_count{0};
    int max_count{1023};
  };

  struct Config
  {
    std::string device;
    int baud_rate{500000};
    std::vector<int> ids{1, 2, 3, 4};
    std::array<Calibration, kServoCount> calibration;
    double counts_per_degree{1023.0 / 270.0};
    double update_rate_hz{200.0};
    int response_timeout_ms{5};
    bool rx_echo{false};
  };

  explicit ScsServoDriver(Config config);
  ~ScsServoDriver();

  bool start();
  void stop();
  void setTargets(const ServoTargets& targets);
  ServoStates states() const;

private:
  using Clock = std::chrono::steady_clock;

  bool validConfig() const;
  void run();
  bool sendPositions(const ServoTargets& targets);
  bool setTorque(uint8_t id, bool enabled);
  bool readPosition(std::size_t slot);
  bool sendPacket(uint8_t id, uint8_t instruction, const uint8_t* parameters,
                  std::size_t count, uint8_t* reply = nullptr,
                  std::size_t reply_count = 0, uint8_t* status = nullptr);
  bool readStatus(uint8_t id, uint8_t* reply, std::size_t count,
                  uint8_t& status, Clock::time_point deadline);

  Config config_;
  UartDriver uart_;
  mutable std::mutex mutex_;
  std::condition_variable wake_;
  std::thread worker_;
  bool stopping_{false};
  ServoTargets targets_{};
  ServoStates states_{};
  std::array<Clock::time_point, kServoCount> last_feedback_{};
};

}  // namespace radxa
