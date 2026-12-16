#include "config.h"

#if INA228_FLAG
#include "sensors/power_monitor/ina228.h"

namespace
{
constexpr uint8_t REG_CONFIG = 0x00;
constexpr uint8_t REG_ADC_CONFIG = 0x01;
constexpr uint8_t REG_VSHUNT = 0x04;
constexpr uint8_t REG_VBUS = 0x05;
constexpr uint8_t REG_DIAG_ALRT = 0x0B;
constexpr uint8_t REG_MANUFACTURER_ID = 0x3E;
constexpr uint8_t REG_DEVICE_ID = 0x3F;

constexpr uint16_t CONFIG_VALUE = 0x0010; // ADCRANGE = 1
constexpr uint16_t ADC_CONFIG_VALUE = 0xB6EA; // Continuous bus and shunt, 280 us each, average 16
constexpr uint16_t DIAG_ALATCH = 0x8000;
constexpr uint16_t DIAG_CNVRF = 0x0002;
constexpr uint16_t DIAG_MEMSTAT = 0x0001;
constexpr uint16_t DIAG_VALID = DIAG_ALATCH | DIAG_MEMSTAT;
// HAL counts time spent preempted by higher-priority tasks during a transfer.
constexpr uint32_t I2C_TIMEOUT_MS = 10;

// Indexed by INA228::Step. DIAG_ALRT is read at three distinct points.
constexpr uint8_t registers[] = {
  REG_MANUFACTURER_ID, REG_DEVICE_ID, REG_CONFIG, REG_DIAG_ALRT, REG_ADC_CONFIG, REG_CONFIG, REG_ADC_CONFIG,
  REG_DIAG_ALRT, REG_DIAG_ALRT, REG_VSHUNT, REG_VBUS, REG_DIAG_ALRT
};
}

INA228::InitResult INA228::init()
{
  diagnostics_ = {};
  if (!readRegister(ManufacturerId) || !readRegister(DeviceId))
    return InitResult::NoResponse;
  if (!matches(ManufacturerId, 0x5449) || !matches(DeviceId, 0x2280, 0xFFF0))
    return InitResult::UnsupportedDevice;

  if (!writeRegister(WriteConfig, CONFIG_VALUE) ||
      !writeRegister(WriteDiag, DIAG_ALATCH) ||
      !writeRegister(WriteAdc, ADC_CONFIG_VALUE))
    return InitResult::ConfigurationError;

  // configurationMatches also runs independently for periodic verification.
  const uint16_t completed = diagnostics_.valid;
  const bool config_ok = configurationMatches();
  diagnostics_.valid |= completed;
  if (!config_ok || !readRegister(Diag) || !matches(Diag, DIAG_VALID, DIAG_VALID))
    return InitResult::ConfigurationError;

  return InitResult::Ready;
}

bool INA228::configurationMatches()
{
  diagnostics_.valid = 0;
#if defined(DEBUG) && INA228_FLAG
  diagnostics_.codes = {};
#endif
  return readRegister(Config) && matches(Config, CONFIG_VALUE) &&
         readRegister(AdcConfig) && matches(AdcConfig, ADC_CONFIG_VALUE);
}

INA228::SampleResult INA228::read(float& voltage, float& current)
{
  diagnostics_.valid = 0;
#if defined(DEBUG) && INA228_FLAG
  diagnostics_.codes = {};
#endif
  if (!readRegister(PreDiag) || !matches(PreDiag, DIAG_VALID, DIAG_VALID))
    return SampleResult::Fault;
  if (!(diagnostics_.values[PreDiag] & DIAG_CNVRF))
    {
      diagnostics_.rejection = Rejection::NotReady;
      return SampleResult::NoSample;
    }

  uint32_t shunt_code, bus_code;
  if (!readConversion(Shunt, shunt_code) || !readConversion(Bus, bus_code) ||
      !readRegister(PostDiag) || !matches(PostDiag, DIAG_VALID, DIAG_VALID))
    return SampleResult::Fault;

  // The first DIAG read cleared CNVRF. If set again, conversion crossed the pair.
  if (diagnostics_.values[PostDiag] & DIAG_CNVRF)
    {
      diagnostics_.rejection = Rejection::Crossed;
      return SampleResult::NoSample;
    }
  if (shunt_code == 0x7FFFFU || shunt_code == 0x80000U)
    {
      diagnostics_.rejection = Rejection::ShuntEndpoint;
      return SampleResult::NoSample;
    }
  if (bus_code & 0x80000U)
    {
      diagnostics_.rejection = Rejection::BusSign;
      return SampleResult::NoSample;
    }

  const int32_t shunt_counts = (shunt_code & 0x80000U) ? int32_t(shunt_code) - 0x100000 : int32_t(shunt_code);
  const float shunt_voltage = float(shunt_counts) * 78.125e-9f;
  voltage = float(bus_code) * 195.3125e-6f;
  current = shunt_voltage / shunt_resistance_; // Positive from shunt IN+ to IN-
  return SampleResult::Fresh;
}

bool INA228::recordTransfer(Step step, uint8_t bytes, HAL_StatusTypeDef status)
{
  diagnostics_.error = status == HAL_OK ? 0 : HAL_I2C_GetError(hi2c_);
#if defined(DEBUG) && INA228_FLAG
  auto& transfer = diagnostics_.transfer;
  if (status != HAL_OK)
    {
      transfer.end_ms = HAL_GetTick();
      transfer.isr_after = hi2c_->Instance->ISR;
      transfer.xfer_count = hi2c_->XferCount;
      transfer.dt_ms = transfer.end_ms - transfer.start_ms;
      transfer.busy_before = (transfer.isr_before & I2C_ISR_BUSY) != 0;
      transfer.busy_after = (transfer.isr_after & I2C_ISR_BUSY) != 0;
      transfer.error_may_be_stale = status == HAL_BUSY;
    }
  else
    transfer = {}; // A failed comparison has no transfer failure data.
#endif
  diagnostics_.status = status;
  diagnostics_.step = step;
  diagnostics_.reg = registers[step];
  diagnostics_.bytes = bytes;
  diagnostics_.mask = 0;
  if (status != HAL_OK) return false;
  if (bytes == 2) diagnostics_.valid |= 1U << step;
  return true;
}

bool INA228::matches(Step step, uint16_t expected, uint16_t mask)
{
  if ((diagnostics_.values[step] & mask) == expected) return true;

  diagnostics_.step = step;
  diagnostics_.reg = registers[step];
  diagnostics_.expected = expected;
  diagnostics_.mask = mask;
  return false;
}

bool INA228::readRegister(Step step)
{
  uint8_t data[2];
#if defined(DEBUG) && INA228_FLAG
  diagnostics_.transfer.start_ms = HAL_GetTick();
  diagnostics_.transfer.isr_before = hi2c_->Instance->ISR;
#endif
  const auto status = HAL_I2C_Mem_Read(hi2c_, hal_address_, registers[step], I2C_MEMADD_SIZE_8BIT,
                                      data, sizeof(data), I2C_TIMEOUT_MS);
  if (!recordTransfer(step, sizeof(data), status)) return false;

  diagnostics_.values[step] = (uint16_t(data[0]) << 8) | data[1];
  return true;
}

bool INA228::writeRegister(Step step, uint16_t value)
{
  uint8_t data[2] = {uint8_t(value >> 8), uint8_t(value)};
  diagnostics_.values[step] = value;
#if defined(DEBUG) && INA228_FLAG
  diagnostics_.transfer.start_ms = HAL_GetTick();
  diagnostics_.transfer.isr_before = hi2c_->Instance->ISR;
#endif
  const auto status = HAL_I2C_Mem_Write(hi2c_, hal_address_, registers[step], I2C_MEMADD_SIZE_8BIT,
                                       data, sizeof(data), I2C_TIMEOUT_MS);
  return recordTransfer(step, sizeof(data), status);
}

bool INA228::readConversion(Step step, uint32_t& code)
{
  uint8_t data[3];
#if defined(DEBUG) && INA228_FLAG
  diagnostics_.transfer.start_ms = HAL_GetTick();
  diagnostics_.transfer.isr_before = hi2c_->Instance->ISR;
#endif
  const auto status = HAL_I2C_Mem_Read(hi2c_, hal_address_, registers[step], I2C_MEMADD_SIZE_8BIT,
                                      data, sizeof(data), I2C_TIMEOUT_MS);
  if (!recordTransfer(step, sizeof(data), status)) return false;

  const uint32_t raw = (uint32_t(data[0]) << 16) | (uint32_t(data[1]) << 8) | uint32_t(data[2]);
  code = raw >> 4;
#if defined(DEBUG) && INA228_FLAG
  if (step == Shunt)
    {
      diagnostics_.codes.shunt_code = code;
      diagnostics_.codes.shunt_valid = true;
    }
  else
    {
      diagnostics_.codes.bus_code = code;
      diagnostics_.codes.bus_valid = true;
    }
#endif
  return true;
}
#endif
