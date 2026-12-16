#ifndef INA228_H
#define INA228_H

#include "config.h"

class INA228
{
public:
  enum class InitResult { Ready, NoResponse, UnsupportedDevice, ConfigurationError };
  enum class SampleResult { Fresh, NoSample, Fault };

  enum Rejection : uint8_t { NotReady, Crossed, ShuntEndpoint, BusSign, RejectionCount };
  enum Step : uint8_t
  {
    ManufacturerId, DeviceId, WriteConfig, WriteDiag, WriteAdc, Config, AdcConfig, Diag,
    PreDiag, Shunt, Bus, PostDiag
  };

  struct Diagnostics
  {
    Step step;
    HAL_StatusTypeDef status;
    uint32_t error;
    uint16_t expected, mask;
    uint16_t values[PostDiag + 1]; // Raw register words or intended writes.
    uint16_t valid;
    uint8_t reg, bytes;
    Rejection rejection;
#if defined(DEBUG) && INA228_FLAG
    struct
    {
      uint32_t start_ms, end_ms, dt_ms;
      uint32_t isr_before, isr_after;
      uint16_t xfer_count;
      bool busy_before, busy_after, error_may_be_stale;
    } transfer;
    struct
    {
      uint32_t shunt_code, bus_code;
      bool shunt_valid, bus_valid;
    } codes;
#endif
  };

  INA228(I2C_HandleTypeDef* hi2c, uint8_t address, float shunt_resistance)
    : hi2c_(hi2c), hal_address_(uint16_t(address) << 1), shunt_resistance_(shunt_resistance)
  {
  }

  InitResult init();
  bool configurationMatches();
  SampleResult read(float& voltage, float& current);

  const Diagnostics& diagnostics() const { return diagnostics_; }

private:
  bool recordTransfer(Step step, uint8_t bytes, HAL_StatusTypeDef status);
  bool matches(Step step, uint16_t expected, uint16_t mask = 0xFFFF);
  bool readRegister(Step step);
  bool writeRegister(Step step, uint16_t value);
  bool readConversion(Step step, uint32_t& code);

  Diagnostics diagnostics_{};
  I2C_HandleTypeDef* hi2c_;
  uint16_t hal_address_;
  float shunt_resistance_;
};

#endif
