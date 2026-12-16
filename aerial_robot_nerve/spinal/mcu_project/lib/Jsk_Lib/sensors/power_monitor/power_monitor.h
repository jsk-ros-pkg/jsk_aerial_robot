#ifndef JSK_LIB_POWER_MONITOR_H
#define JSK_LIB_POWER_MONITOR_H

#include <ros.h>
#include "sensors/power_monitor/ina228.h"

namespace PowerMonitor
{
// A null sensor reserves the bus for the external magnetometer.
// An onboard consumer receives fresh volts even when ROS is disconnected.
void init(ros::NodeHandle* nh, INA228* sensor, void (*on_voltage)(float) = nullptr);
void powerMonitorTask(void const * argument);
}

#endif
