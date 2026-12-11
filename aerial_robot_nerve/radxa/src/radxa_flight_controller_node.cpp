#include <array>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <limits>
#include <string>
#include <sys/file.h>
#include <unistd.h>
#include <utility>
#include <vector>

#include <ros/ros.h>
#include <std_msgs/Float32.h>
#include <spinal/PwmTest.h>
#include <spinal/ServoControlCmd.h>
#include <spinal/ServoStates.h>
#include <spinal/ServoTorqueCmd.h>

#include <radxa/control/flight_controller.h>
#include <radxa/control/state_estimate.h>

#include <radxa/radxa_board_io.h>

namespace
{

class ProcessLock
{
public:
  bool acquire(const char* path)
  {
    fd_ = ::open(path, O_CREAT | O_RDWR | O_CLOEXEC, 0660);
    if (fd_ < 0) {
      std::cerr << "failed to open Radxa flight-controller lock " << path << ": "
                << std::strerror(errno) << std::endl;
      return false;
    }
    if (::flock(fd_, LOCK_EX | LOCK_NB) < 0) {
      const int error = errno;
      std::cerr << "another radxa_flight_controller_node is already running: "
                << std::strerror(error) << " (errno " << error << ")"
                << std::endl;
      ::close(fd_);
      fd_ = -1;
      return false;
    }
    return true;
  }

  ~ProcessLock()
  {
    if (fd_ >= 0) {
      ::close(fd_);
    }
  }

private:
  int fd_{-1};
};

template <typename T, std::size_t N>
void loadArray(ros::NodeHandle& nh, const std::string& name,
               std::array<T, N>& values)
{
  std::vector<T> parameter;
  if (!nh.getParam(name, parameter)) {
    return;
  }
  if (parameter.size() != N) {
    ROS_WARN_STREAM("~" << name << " must contain " << N << " values");
    return;
  }
  std::copy(parameter.begin(), parameter.end(), values.begin());
}

template <typename T>
bool loadParam(ros::NodeHandle& nh, const std::string& name, T& value)
{
  if (!nh.hasParam(name) || nh.getParam(name, value)) {
    return true;
  }
  ROS_ERROR_STREAM("Invalid parameter " << nh.resolveName(name));
  return false;
}

bool loadScsConfig(ros::NodeHandle& pnh, radxa::ScsServoDriver::Config& config)
{
  ros::NodeHandle nh(pnh, "scs");
  if (!loadParam(nh, "device", config.device) || !loadParam(nh, "baud_rate", config.baud_rate) ||
      !loadParam(nh, "ids", config.ids) ||
      !loadParam(nh, "counts_per_degree", config.counts_per_degree) ||
      !loadParam(nh, "update_rate_hz", config.update_rate_hz) ||
      !loadParam(nh, "response_timeout_ms", config.response_timeout_ms) ||
      !loadParam(nh, "rx_echo", config.rx_echo)) {
    return false;
  }

  using Calibration = radxa::ScsServoDriver::Calibration;
  const std::pair<const char*, int Calibration::*> parameters[] = {
      {"center_counts", &Calibration::center_count},
      {"directions", &Calibration::direction},
      {"min_counts", &Calibration::min_count},
      {"max_counts", &Calibration::max_count},
  };
  for (const auto& parameter : parameters) {
    if (!nh.hasParam(parameter.first)) {
      continue;
    }
    std::vector<int> values;
    if (!loadParam(nh, parameter.first, values)) {
      return false;
    }
    if (values.size() != config.ids.size() || values.size() > config.calibration.size()) {
      ROS_ERROR_STREAM(nh.resolveName(parameter.first) << " must have one value per SCS0002 ID");
      return false;
    }
    for (std::size_t slot = 0; slot < values.size(); ++slot) {
      config.calibration[slot].*parameter.second = values[slot];
    }
  }
  return true;
}

bool loadBoardConfig(ros::NodeHandle& pnh, radxa::RadxaBoardConfig& config)
{
  pnh.param("i2c_device", config.i2c_device, config.i2c_device);

  int imu_address = config.imu.address;
  pnh.param("imu_address", imu_address, imu_address);
  config.imu.address = static_cast<uint8_t>(imu_address);
  pnh.param("enable_magnetometer", config.imu.enable_magnetometer,
            config.imu.enable_magnetometer);
  pnh.param("require_magnetometer", config.imu.require_magnetometer,
            config.imu.require_magnetometer);
  loadArray(pnh, "imu_axis_map", config.imu.axis_map);
  loadArray(pnh, "imu_axis_sign", config.imu.axis_sign);
  loadArray(pnh, "mag_axis_map", config.imu.mag_axis_map);
  loadArray(pnh, "mag_axis_sign", config.imu.mag_axis_sign);
  loadArray(pnh, "accel_bias", config.imu.accel_bias);
  loadArray(pnh, "gyro_bias", config.imu.gyro_bias);
  loadArray(pnh, "mag_bias", config.imu.mag_bias);
  loadArray(pnh, "mag_scale", config.imu.mag_scale);

  int adc_address = config.adc.address;
  int adc_channel = config.adc.channel;
  pnh.param("adc_address", adc_address, adc_address);
  pnh.param("adc_channel", adc_channel, adc_channel);
  config.adc.address = static_cast<uint8_t>(adc_address);
  config.adc.channel = static_cast<uint8_t>(adc_channel);
  pnh.param("voltage_divider_ratio", config.adc.divider_ratio,
            config.adc.divider_ratio);
  pnh.param("adc_scale", config.adc.adc_scale, config.adc.adc_scale);

  pnh.getParam("dshot_spi_devices", config.dshot_spi_devices);
  int dshot_speed = static_cast<int>(config.dshot_spi_speed_hz);
  pnh.param("dshot_spi_speed_hz", dshot_speed, dshot_speed);
  config.dshot_spi_speed_hz = static_cast<uint32_t>(dshot_speed);
  loadArray(pnh, "dshot_reversed", config.dshot_reversed);
  pnh.param("require_all_dshot_channels", config.require_all_dshot_channels,
            config.require_all_dshot_channels);

  if (!loadParam(pnh, "servo_backend", config.servo_backend)) {
    return false;
  }
  if (config.servo_backend == "scs0002") {
    return loadScsConfig(pnh, config.scs);
  }

  std::vector<int> pwm_chips;
  std::vector<int> pwm_channels;
  if (pnh.getParam("pwm_chips", pwm_chips) && pwm_chips.size() == 4) {
    for (std::size_t i = 0; i < 4; ++i) {
      config.pwm[i].chip = pwm_chips[i];
    }
  }
  if (pnh.getParam("pwm_channels", pwm_channels) &&
      pwm_channels.size() == 4) {
    for (std::size_t i = 0; i < 4; ++i) {
      config.pwm[i].channel = pwm_channels[i];
    }
  }
  pnh.param("pwm_frequency_hz", config.pwm_frequency_hz,
            config.pwm_frequency_hz);
  pnh.param("pwm_angle_range", config.pwm_angle_range, config.pwm_angle_range);
  loadArray(pnh, "pwm_initial_duty", config.pwm_initial_duty);
  return true;
}

class RadxaFlightControllerNode
{
public:
  explicit RadxaFlightControllerNode(radxa::RadxaBoardConfig config)
    : nh_(), pnh_("~"), board_(std::move(config))
  {
  }

  bool init()
  {
    pnh_.param("control_rate_hz", control_rate_hz_, 500.0);
    pnh_.param("imu_timeout", imu_timeout_, 0.1);
    pnh_.param("imu_zero_on_startup", imu_zero_on_startup_, true);
    pnh_.param("imu_zero_duration_sec", imu_zero_duration_sec_, 3.0);
    pnh_.param("imu_zero_sample_rate_hz", imu_zero_sample_rate_hz_, 500.0);
    pnh_.param("voltage_read_rate_hz", voltage_read_rate_hz_, 50.0);
    pnh_.param("voltage_filter_alpha", voltage_filter_alpha_, 0.01F);
    pnh_.param("servo_state_rate_hz", servo_state_rate_hz_, 50.0);
    voltage_filter_alpha_ = std::clamp(voltage_filter_alpha_, 0.0F, 1.0F);
    if (servo_state_rate_hz_ <= 0.0) {
      ROS_FATAL("~servo_state_rate_hz must be positive");
      return false;
    }
    if (!board_.init()) {
      ROS_FATAL("failed to initialize Cubie A7Z hardware");
      return false;
    }
    const auto initial_states = board_.servoStates();
    for (std::size_t slot = 0; slot < board_.servoCount(); ++slot) {
      servo_targets_[slot] = {initial_states[slot].angle_deg, !board_.usesScsServos()};
    }

    if (imu_zero_on_startup_) {
      ROS_WARN_STREAM("IMU gyro zeroing: keep Crobat completely stationary for "
                      << imu_zero_duration_sec_ << " seconds");
      std::array<float, 3> applied_bias{};
      if (!board_.zeroImuGyro(imu_zero_duration_sec_,
                              imu_zero_sample_rate_hz_, applied_bias)) {
        ROS_FATAL("failed to zero ICM-20948 gyroscope");
        return false;
      }
      ROS_INFO_STREAM("IMU gyro zero complete; bias [rad/s] = ["
                      << applied_bias[0] << ", " << applied_bias[1] << ", "
                      << applied_bias[2] << "]");
    }

    estimator_.init(&nh_);
    controller_.init(&nh_, &estimator_);

    battery_pub_ = nh_.advertise<std_msgs::Float32>("battery_voltage_status", 1);
    adc_scale_sub_ = nh_.subscribe("set_adc_scale", 1,
                                   &RadxaFlightControllerNode::adcScaleCallback, this);
    pwm_test_sub_ = nh_.subscribe("pwm_test", 1,
                                  &RadxaFlightControllerNode::pwmTestCallback, this);
    servo_control_sub_ = nh_.subscribe("extra_servo_cmd", 1,
        &RadxaFlightControllerNode::servoControlCallback, this);
    servo_torque_sub_ = nh_.subscribe("extra_servo_torque_enable", 1,
        &RadxaFlightControllerNode::servoTorqueCallback, this);
    if (board_.usesScsServos()) {
      joint_torque_sub_ = nh_.subscribe("servo/torque_enable", 1,
          &RadxaFlightControllerNode::jointTorqueCallback, this);
    }
    servo_state_pub_ = nh_.advertise<spinal::ServoStates>("servo/states", 1);

    last_imu_success_ = ros::SteadyTime::now();
    next_voltage_read_ = ros::SteadyTime::now();
    next_servo_state_publish_ = ros::SteadyTime::now();
    ROS_INFO_STREAM("Radxa flight controller ready: " << board_.dshotChannelCount()
                    << "/4 DShot channels configured");
    return true;
  }

  void run()
  {
    ros::WallRate rate(control_rate_hz_);
    while (ros::ok()) {
      ros::spinOnce();

      radxa::ImuSample imu;
      if (board_.readImu(imu)) {
        estimator_.getAttEstimator()->setAcc(
            imu.acc_mps2[0], imu.acc_mps2[1], imu.acc_mps2[2]);
        estimator_.getAttEstimator()->setGyro(
            imu.gyro_radps[0], imu.gyro_radps[1], imu.gyro_radps[2]);
        estimator_.getAttEstimator()->setMag(
            imu.mag_tesla[0], imu.mag_tesla[1], imu.mag_tesla[2]);
        estimator_.update();
        last_imu_success_ = ros::SteadyTime::now();
      } else {
        ROS_ERROR_THROTTLE(1.0, "failed to read ICM-20948");
      }

      updateBattery();
      controller_.update();

      const bool imu_healthy =
          (ros::SteadyTime::now() - last_imu_success_).toSec() <= imu_timeout_;
      std::array<float, 4> outputs{};
      if (!imu_healthy) {
        ROS_ERROR_THROTTLE(1.0, "IMU timeout: forcing every DShot output low");
      } else {
        bool controller_output_valid = true;
        for (std::size_t i = 0; i < outputs.size(); ++i) {
          outputs[i] = controller_.getAttController().getPwm(i);
          controller_output_valid =
              controller_output_valid && std::isfinite(outputs[i]);
        }
        if (!controller_output_valid) {
          ROS_ERROR_THROTTLE(
              1.0,
              "non-finite attitude-controller PWM: [%g, %g, %g, %g]; "
              "DShot stop is being sent",
              outputs[0], outputs[1], outputs[2], outputs[3]);
        }
      }
      const bool dshot_enabled = imu_healthy && (controller_.isArmed() || pwm_test_active_);
      if (!board_.setMotorOutputs(outputs.data(), outputs.size(), dshot_enabled)) {
        ROS_ERROR_THROTTLE(1.0, "failed to update one or more motor outputs");
      }
      if (!board_.setServoTargets(servo_targets_)) {
        ROS_ERROR_THROTTLE(1.0, "failed to update one or more servo targets");
      }
      publishServoStates();
      rate.sleep();
    }
    board_.stopOutputs();
  }

private:
  void updateBattery()
  {
    const ros::SteadyTime now = ros::SteadyTime::now();
    if (now < next_voltage_read_) {
      return;
    }
    next_voltage_read_ = now + ros::WallDuration(1.0 / voltage_read_rate_hz_);

    float voltage = 0.0F;
    if (!board_.readBatteryVoltage(voltage)) {
      ROS_WARN_THROTTLE(1.0, "failed to read ADS1015 battery voltage");
      return;
    }
    if (voltage <= 0.0F) {
      ROS_WARN_THROTTLE(1.0,
                        "ADS1015 battery input is zero or negative");
      return;
    }
    if (!voltage_valid_) {
      filtered_voltage_ = voltage;
      voltage_valid_ = true;
    } else {
      filtered_voltage_ = (1.0F - voltage_filter_alpha_) * filtered_voltage_ +
                          voltage_filter_alpha_ * voltage;
    }
    controller_.getAttController().setMeasuredVoltage(filtered_voltage_);

    if ((now - last_voltage_publish_).toSec() >= 0.1) {
      std_msgs::Float32 message;
      message.data = filtered_voltage_;
      battery_pub_.publish(message);
      last_voltage_publish_ = now;
    }
  }

  void adcScaleCallback(const std_msgs::Float32ConstPtr& message)
  {
    if (message->data <= 0.0F) {
      ROS_WARN("set_adc_scale must be positive");
      return;
    }
    board_.setAdcScale(message->data);
    pnh_.setParam("adc_scale", message->data);
    voltage_valid_ = false;
    ROS_INFO_STREAM("ADC scale changed to " << message->data
                    << " battery volts/count");
  }

  void pwmTestCallback(const spinal::PwmTestConstPtr& message)
  {
    pwm_test_active_ = !message->pwms.empty();
  }

  void servoControlCallback(const spinal::ServoControlCmdConstPtr& message)
  {
    if (message->index.size() != message->angles.size()) {
      ROS_ERROR("extra_servo_cmd index/angles sizes do not match");
      return;
    }
    for (std::size_t i = 0; i < message->index.size(); ++i) {
      const uint8_t index = message->index[i];
      if (index < 4 || static_cast<std::size_t>(index - 4) >= board_.servoCount()) {
        ROS_WARN_STREAM("extra_servo_cmd index " << static_cast<int>(index)
                        << " has no configured Radxa servo");
        continue;
      }
      const std::size_t slot = index - 4;
      servo_targets_[slot].angle_deg = static_cast<float>(message->angles[i]);
      // PWM retains its implicit enable. On the serial bus, an explicit torque command persists.
      if (!board_.usesScsServos() || !explicit_torque_[slot]) {
        servo_targets_[slot].enabled = true;
      }
    }
  }

  void servoTorqueCallback(const spinal::ServoTorqueCmdConstPtr& message)
  {
    setServoTorque(*message, 4);
  }

  void jointTorqueCallback(const spinal::ServoTorqueCmdConstPtr& message)
  {
    setServoTorque(*message, 1);
  }

  void setServoTorque(const spinal::ServoTorqueCmd& message, uint8_t first_index)
  {
    if (message.index.size() != message.torque_enable.size()) {
      ROS_ERROR("servo torque command index/enable sizes do not match");
      return;
    }
    for (std::size_t i = 0; i < message.index.size(); ++i) {
      const uint8_t index = message.index[i];
      if (index >= first_index && static_cast<std::size_t>(index - first_index) < board_.servoCount()) {
        const std::size_t slot = index - first_index;
        servo_targets_[slot].enabled = message.torque_enable[i] != 0;
        explicit_torque_[slot] = true;
      }
    }
  }

  void publishServoStates()
  {
    const ros::SteadyTime now = ros::SteadyTime::now();
    if (now < next_servo_state_publish_) {
      return;
    }
    next_servo_state_publish_ =
        now + ros::WallDuration(1.0 / servo_state_rate_hz_);

    const auto states = board_.servoStates();
    spinal::ServoStates message;
    message.stamp = ros::Time::now();
    for (std::size_t slot = 0; slot < board_.servoCount(); ++slot) {
      if (!states[slot].valid) {
        ROS_WARN_THROTTLE(1.0, "SCS0002 servo position feedback timed out");
        continue;
      }
      // ServoBridge expects joint IDs 1..4, independent of the UART IDs or PWM ports.
      spinal::ServoState state;
      state.index = static_cast<uint8_t>(slot + 1);
      const float angle = std::clamp(states[slot].angle_deg,
          static_cast<float>(std::numeric_limits<int16_t>::min()),
          static_cast<float>(std::numeric_limits<int16_t>::max()));
      state.angle = static_cast<int16_t>(std::lround(angle));
      state.error = states[slot].error;
      message.servos.push_back(state);
    }
    if (!message.servos.empty()) {
      servo_state_pub_.publish(message);
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  radxa::RadxaBoardIo board_;
  RadxaStateEstimate estimator_;
  RadxaFlightController controller_;

  ros::Publisher battery_pub_;
  ros::Publisher servo_state_pub_;
  ros::Subscriber adc_scale_sub_;
  ros::Subscriber pwm_test_sub_;
  ros::Subscriber servo_control_sub_;
  ros::Subscriber servo_torque_sub_;
  ros::Subscriber joint_torque_sub_;

  double control_rate_hz_{500.0};
  double imu_timeout_{0.1};
  bool imu_zero_on_startup_{true};
  double imu_zero_duration_sec_{3.0};
  double imu_zero_sample_rate_hz_{500.0};
  double voltage_read_rate_hz_{50.0};
  float voltage_filter_alpha_{0.01F};
  float filtered_voltage_{0.0F};
  double servo_state_rate_hz_{50.0};
  bool voltage_valid_{false};
  bool pwm_test_active_{false};
  radxa::ServoTargets servo_targets_{};
  std::array<bool, radxa::kServoCount> explicit_torque_{};
  ros::SteadyTime last_imu_success_;
  ros::SteadyTime next_voltage_read_;
  ros::SteadyTime next_servo_state_publish_;
  ros::SteadyTime last_voltage_publish_;
};

}  // namespace

int main(int argc, char** argv)
{
  // Acquire this before ros::init. A duplicate ROS node name can otherwise
  // cause the master to stop the healthy instance before hardware init fails.
  ProcessLock process_lock;
  if (!process_lock.acquire("/tmp/radxa_flight_controller_node.lock")) {
    return 1;
  }
  ros::init(argc, argv, "radxa_flight_controller");
  ros::NodeHandle pnh("~");
  radxa::RadxaBoardConfig config;
  if (!loadBoardConfig(pnh, config)) {
    return 1;
  }
  RadxaFlightControllerNode node(std::move(config));
  if (!node.init()) {
    return 1;
  }
  node.run();
  return 0;
}
