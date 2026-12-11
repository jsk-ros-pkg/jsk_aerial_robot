#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>

struct serial_handle;

namespace radxa
{

// UART transport for a converter that handles direction on the one-wire bus.
class UartDriver
{
public:
  UartDriver() = default;
  ~UartDriver();
  UartDriver(const UartDriver&) = delete;
  UartDriver& operator=(const UartDriver&) = delete;

  bool open(const std::string& device, uint32_t baud_rate);
  void close();
  bool send(const uint8_t* data, std::size_t length);
  bool readByte(uint8_t& byte, std::chrono::steady_clock::time_point deadline);

private:
  serial_handle* serial_{nullptr};
};

}  // namespace radxa
