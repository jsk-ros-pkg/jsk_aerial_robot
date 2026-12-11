#include <radxa/uart_driver.h>

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <sys/file.h>
#include <termios.h>

extern "C" {
#include <serial.h>
}

namespace radxa
{

UartDriver::~UartDriver()
{
  close();
}

bool UartDriver::open(const std::string& device, uint32_t baud_rate)
{
  close();
  serial_ = serial_new();
  if (!serial_) {
    return false;
  }
  if (serial_open(serial_, device.c_str(), baud_rate) < 0) {
    std::cerr << "UART open failed: " << serial_errmsg(serial_) << std::endl;
    close();
    return false;
  }
  const int fd = serial_fd(serial_);
  if (::fcntl(fd, F_SETFD, FD_CLOEXEC) < 0 || ::flock(fd, LOCK_EX | LOCK_NB) < 0) {
    std::cerr << "Failed to acquire UART " << device << ": "
              << std::strerror(errno) << std::endl;
    close();
    return false;
  }
  uint32_t actual_baud_rate = 0;
  if (serial_get_baudrate(serial_, &actual_baud_rate) < 0 || actual_baud_rate != baud_rate) {
    std::cerr << "UART " << device << " did not accept baud rate " << baud_rate << std::endl;
    close();
    return false;
  }
  return true;
}

void UartDriver::close()
{
  if (serial_) {
    serial_close(serial_);
    serial_free(serial_);
    serial_ = nullptr;
  }
}

bool UartDriver::send(const uint8_t* data, std::size_t length)
{
  if (!serial_ || ::tcflush(serial_fd(serial_), TCIFLUSH) < 0) {
    return false;
  }
  std::size_t written = 0;
  while (written < length) {
    const int count = serial_write(serial_, data + written, length - written);
    if (count < 0 && serial_errno(serial_) == EINTR) {
      continue;
    }
    if (count <= 0) {
      return false;
    }
    written += static_cast<std::size_t>(count);
  }
  return serial_flush(serial_) == 0;
}

bool UartDriver::readByte(uint8_t& byte, std::chrono::steady_clock::time_point deadline)
{
  if (!serial_) {
    return false;
  }
  auto now = std::chrono::steady_clock::now();
  while (now < deadline) {
    const auto timeout = std::chrono::ceil<std::chrono::milliseconds>(deadline - now);
    const int count = serial_read(serial_, &byte, 1, static_cast<int>(timeout.count()));
    if (count >= 0 || serial_errno(serial_) != EINTR) {
      return count == 1;
    }
    now = std::chrono::steady_clock::now();
  }
  return false;
}

}  // namespace radxa
