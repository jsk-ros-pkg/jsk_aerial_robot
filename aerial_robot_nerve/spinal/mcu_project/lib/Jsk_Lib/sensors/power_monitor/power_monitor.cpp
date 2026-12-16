#include "config.h"

#if INA228_FLAG
#include "sensors/power_monitor/power_monitor.h"
#include "flashmemory/flashmemory.h"
#include "cmsis_os.h"
#include <cstdio>
#include <std_msgs/Float32.h>

namespace PowerMonitor
{
static ros::NodeHandle* nh_;
static INA228* ina228_;
static void (*on_voltage_)(float);
static std_msgs::Float32 voltage_msg_, current_msg_, power_msg_;
static ros::Publisher voltage_pub_("power_monitor/voltage", &voltage_msg_);
static ros::Publisher current_pub_("power_monitor/current", &current_msg_);
static ros::Publisher power_pub_("power_monitor/power", &power_msg_);

void init(ros::NodeHandle* nh, INA228* sensor, void (*on_voltage)(float))
{
  nh_ = nh;
  ina228_ = sensor;
  on_voltage_ = on_voltage;
  nh_->advertise(voltage_pub_);
  nh_->advertise(current_pub_);
  nh_->advertise(power_pub_);
}

enum Ina228Context { None, Startup, Retry, Periodic, Sample };

#ifdef DEBUG
struct alignas(32) Ina228Debug
{
  enum StartupState { NotRun, ExternalMag, Probed };
  struct
  {
    StartupState state;
    INA228::InitResult result;
    INA228::Diagnostics diagnostics;
  } startup;
  bool configured;
  INA228::Diagnostics last_ready;

  struct Fault
  {
    bool valid;
    Ina228Context context;
    uint32_t tick_ms;
    bool scl_after, sda_after, write;
    INA228::Diagnostics diagnostics;
  } first_fault, last_fault;

  uint32_t sample_count, fresh_count, last_fresh_ms;
  uint32_t shunt_code, bus_code;
  float voltage_V, current_A;
  uint16_t pre_diag, post_diag;
  uint32_t rejected[INA228::RejectionCount];
};

static Ina228Debug ina228_debug_{};

static void cleanIna228Debug()
{
  // The aligned type occupies whole D-cache lines in RAM_D1. SWD reads RAM directly.
#if defined(__DCACHE_PRESENT) && __DCACHE_PRESENT
  SCB_CleanDCache_by_Addr(reinterpret_cast<uint32_t*>(&ina228_debug_), sizeof(ina228_debug_));
#endif
}

static void captureIna228State(Ina228Context context, bool configured)
{
  const auto& d = ina228_->diagnostics();
  ina228_debug_.configured = configured;
  if (configured)
    ina228_debug_.last_ready = d;
  else
    {
      auto& fault = ina228_debug_.last_fault;
#if STM32H7_V2
      // H7 v2 I2C3 pins, sampled only after HAL returned.
      fault.scl_after = (GPIOA->IDR & GPIO_PIN_8) != 0;
      fault.sda_after = (GPIOC->IDR & GPIO_PIN_9) != 0;
#endif
      fault.tick_ms = d.status == HAL_OK ? HAL_GetTick() : d.transfer.end_ms;
      fault.context = context;
      fault.write = d.step >= INA228::WriteConfig && d.step <= INA228::WriteAdc;
      fault.diagnostics = d;
      fault.valid = true;
      if (!ina228_debug_.first_fault.valid) ina228_debug_.first_fault = fault;
    }
  cleanIna228Debug();
}
#endif

// Called only by the measurement task, after the last transaction of an attempt.
static void logIna228Attempt(const char* context, bool initialization, bool configured, char (&message)[128])
{
  const auto& d = ina228_->diagnostics();
  static const char* const statuses[] = {"HAL_OK", "HAL_ERROR", "HAL_BUSY", "HAL_TIMEOUT"};
  static const char* const steps[] = {
    "manufacturer", "device", "CONFIG", "DIAG_ALRT", "ADC_CONFIG", "CONFIG", "ADC_CONFIG",
    "DIAG_ALRT", "DIAG_ALRT.pre", "VSHUNT", "VBUS", "DIAG_ALRT.post"
  };

  if (initialization)
    {
      static const INA228::Step fields[] = {
        INA228::ManufacturerId, INA228::DeviceId, INA228::Config, INA228::AdcConfig, INA228::Diag
      };
      char values[5][7];
      for (unsigned i = 0; i < 5; ++i)
        {
          const auto step = fields[i];
          if (d.valid & (1U << step))
            std::snprintf(values[i], sizeof(values[i]), "0x%04X", unsigned(d.values[step]));
          else
            std::snprintf(values[i], sizeof(values[i]), "%s", d.step == step ? "n/a" : "--");
        }

      const auto writeStatus = [&](INA228::Step step) {
        if (d.valid & (1U << step)) return statuses[HAL_OK];
        return d.step == step ? statuses[d.status] : "--";
      };

      std::snprintf(message, sizeof(message), "INA228 %s manufacturer=%s device=%s", context, values[0], values[1]);
      if (nh_->connected() && !FlashMemory::isLock()) nh_->loginfo(message);
      std::snprintf(message, sizeof(message), "INA228 %s writes CONFIG=%s DIAG_ALRT=%s ADC_CONFIG=%s", context,
                    writeStatus(INA228::WriteConfig), writeStatus(INA228::WriteDiag), writeStatus(INA228::WriteAdc));
      if (nh_->connected() && !FlashMemory::isLock()) nh_->loginfo(message);
      std::snprintf(message, sizeof(message), "INA228 %s readback CONFIG=%s ADC_CONFIG=%s DIAG_ALRT=%s%s",
                    context, values[2], values[3], values[4], configured ? " configured" : "");
      if (nh_->connected() && !FlashMemory::isLock()) nh_->loginfo(message);
    }

  if (configured) return;

  if (d.status == HAL_OK)
    {
      std::snprintf(message, sizeof(message),
                    "INA228 %s failed step=%s.check reg=0x%02X HAL_OK actual=0x%04X mask=0x%04X expected=0x%04X",
                    context, steps[d.step], unsigned(d.reg), unsigned(d.values[d.step]),
                    unsigned(d.mask), unsigned(d.expected));
    }
  else
    {
      const bool write = d.step >= INA228::WriteConfig && d.step <= INA228::WriteAdc;
      char value[7] = "n/a";
      if (write) std::snprintf(value, sizeof(value), "0x%04X", unsigned(d.values[d.step]));
      std::snprintf(message, sizeof(message),
                    "INA228 %s failed step=%s.%s reg=0x%02X bytes=%u %s=%s HAL=%s error=0x%08lX",
                    context, steps[d.step], write ? "write" : "read", unsigned(d.reg), unsigned(d.bytes),
                    write ? "intended" : "value", value, statuses[d.status], static_cast<unsigned long>(d.error));
    }
  if (nh_->connected() && !FlashMemory::isLock()) nh_->logwarn(message);
#ifdef DEBUG
  if (d.status != HAL_OK && nh_->connected() && !FlashMemory::isLock())
    {
      const auto& transfer = d.transfer;
      std::snprintf(message, sizeof(message), "INA228 %s dt_ms=%lu ISR=0x%08lX->0x%08lX BUSY=%u->%u", context,
                    static_cast<unsigned long>(transfer.dt_ms), static_cast<unsigned long>(transfer.isr_before),
                    static_cast<unsigned long>(transfer.isr_after), unsigned(transfer.busy_before), unsigned(transfer.busy_after));
      nh_->logwarn(message);
    }
#endif
}

void powerMonitorTask(void const * argument)
{
  const uint32_t poll_interval_ms = 10;
  const uint32_t config_interval_ms = 1000;
  const uint32_t rate_interval_ms = 5000;

  Ina228Context pending = None;
  static char message[128];
  const char* disabled_reason = nullptr;
  bool configured = false;
  // External magnetometer selection takes precedence over the optional I2C3 monitor.
  if (!ina228_)
    {
      disabled_reason = "INA228 disabled: I2C3 reserved for external magnetometer";
#ifdef DEBUG
      ina228_debug_.startup.state = Ina228Debug::ExternalMag;
      cleanIna228Debug();
#endif
    }
  else
    {
      const auto result = ina228_->init();
      pending = Startup;
      if (!on_voltage_ && result == INA228::InitResult::NoResponse)
        disabled_reason = "INA228 disabled: no response to ID probe";
      else if (result == INA228::InitResult::UnsupportedDevice)
        disabled_reason = "INA228 disabled: unsupported I2C device ID";
      configured = result == INA228::InitResult::Ready;
#ifdef DEBUG
      ina228_debug_.startup.state = Ina228Debug::Probed;
      ina228_debug_.startup.result = result;
      ina228_debug_.startup.diagnostics = ina228_->diagnostics();
      captureIna228State(pending, configured);
#endif
    }

  if (disabled_reason)
    {
      while (!nh_->connected() || FlashMemory::isLock()) osDelay(100);
      nh_->logwarn(disabled_reason);
      if (pending == Startup) logIna228Attempt("startup", true, false, message);
      osThreadTerminate(osThreadGetId());
      return;
    }

  bool fault_reported = false;
  bool retry_config_reported = false;
  static INA228::Diagnostics last_failure{};
  uint32_t last_failure_log = 0;
  uint32_t last_poll = osKernelSysTick();
  uint32_t last_config_check = last_poll;
  uint32_t rate_start = last_poll;
  uint32_t fresh_pairs = 0;
  unsigned rejected[INA228::RejectionCount] = {};

  for (;;)
    {
      const uint32_t elapsed = osKernelSysTick() - last_poll;
      osDelay(elapsed < poll_interval_ms ? poll_interval_ms - elapsed : poll_interval_ms);
      last_poll = osKernelSysTick();

      // Onboard battery compensation must keep receiving samples without a ROS bridge.
      if (FlashMemory::isLock() || (!on_voltage_ && !nh_->connected()))
        {
          osDelay(100);
          continue;
        }

      // Offline sampling may overwrite this attempt. Never log it as a later one.
      if (!nh_->connected()) pending = None;
      if (pending != None)
        {
          static const char* const contexts[] = {"", "startup", "retry", "periodic", "sample"};
          if (configured)
            {
              if (pending == Startup || !retry_config_reported)
                logIna228Attempt(contexts[pending], true, true, message);
              retry_config_reported = pending == Retry;
            }
          else
            {
              const auto& d = ina228_->diagnostics();
              const bool changed = d.step != last_failure.step || d.status != last_failure.status ||
                                   d.error != last_failure.error ||
                                   (d.mask && d.values[d.step] != last_failure.values[d.step]);
              if (!fault_reported || (changed && last_poll - last_failure_log >= rate_interval_ms))
                {
                  if (!fault_reported) nh_->logwarn("INA228 measurement unavailable");
                  logIna228Attempt(contexts[pending], pending == Startup || pending == Retry, false, message);
                  last_failure = d;
                  last_failure_log = last_poll;
                  fault_reported = true;
                }
            }
          pending = None;
        }

      if (configured && last_poll - last_config_check >= config_interval_ms)
        {
          configured = ina228_->configurationMatches();
          last_config_check = osKernelSysTick();
          if (!configured)
            {
              pending = Periodic;
#ifdef DEBUG
              captureIna228State(pending, configured);
#endif
              continue;
            }
        }

      if (!configured)
        {
          if (osKernelSysTick() - last_config_check >= config_interval_ms)
            {
              configured = ina228_->init() == INA228::InitResult::Ready;
              pending = Retry;
              last_config_check = osKernelSysTick();
#ifdef DEBUG
              captureIna228State(pending, configured);
#endif
            }
          continue;
        }

      float voltage, current;
      const auto result = ina228_->read(voltage, current);
#ifdef DEBUG
      ++ina228_debug_.sample_count;
      const auto& d = ina228_->diagnostics();
      if (result == INA228::SampleResult::Fresh)
        {
          ina228_debug_.shunt_code = d.codes.shunt_code;
          ina228_debug_.bus_code = d.codes.bus_code;
          ina228_debug_.voltage_V = voltage;
          ina228_debug_.current_A = current;
          ina228_debug_.pre_diag = d.values[INA228::PreDiag];
          ina228_debug_.post_diag = d.values[INA228::PostDiag];
          ina228_debug_.last_fresh_ms = HAL_GetTick();
          ++ina228_debug_.fresh_count;
          if (ina228_debug_.fresh_count == 1) cleanIna228Debug();
        }
      else if (result == INA228::SampleResult::NoSample)
        ++ina228_debug_.rejected[d.rejection];
#endif
      if (result == INA228::SampleResult::Fault)
        {
          pending = Sample;
          configured = false;
          last_config_check = osKernelSysTick();
#ifdef DEBUG
          captureIna228State(pending, configured);
#endif
          continue;
        }
      if (FlashMemory::isLock()) continue;

      if (result == INA228::SampleResult::Fresh)
        {
          if (on_voltage_) on_voltage_(voltage);
          if (nh_->connected() && !FlashMemory::isLock())
            {
              voltage_msg_.data = voltage;
              current_msg_.data = current;
              power_msg_.data = voltage * current;
              voltage_pub_.publish(&voltage_msg_);
              current_pub_.publish(&current_msg_);
              power_pub_.publish(&power_msg_);
            }
          ++fresh_pairs;
          if (fault_reported && nh_->connected() && !FlashMemory::isLock())
            nh_->loginfo("INA228 measurement recovered on fresh pair");
          fault_reported = false;
          retry_config_reported = false;
        }
      else
        {
          ++rejected[ina228_->diagnostics().rejection];
        }

      const uint32_t now = osKernelSysTick();
      const uint32_t rate_elapsed = now - rate_start;
      if (rate_elapsed >= rate_interval_ms)
        {
          if (fresh_pairs && nh_->connected() && !FlashMemory::isLock())
            {
              const unsigned long rate = 1000UL * fresh_pairs / rate_elapsed;
              std::snprintf(message, sizeof(message), "INA228 %lu fresh pairs/s", rate);
              nh_->loginfo(message);
            }
          else if (!fresh_pairs && result == INA228::SampleResult::NoSample && nh_->connected() && !FlashMemory::isLock())
            {
              std::snprintf(message, sizeof(message),
                            "INA228 no fresh pairs: not_ready=%u crossed=%u shunt_endpoint=%u bus_sign=%u",
                            rejected[INA228::NotReady], rejected[INA228::Crossed],
                            rejected[INA228::ShuntEndpoint], rejected[INA228::BusSign]);
              nh_->logwarn(message);
            }
          for (auto& count : rejected) count = 0;
#ifdef DEBUG
          cleanIna228Debug();
#endif
          rate_start = now;
          fresh_pairs = 0;
        }
    }
}
}
#endif
