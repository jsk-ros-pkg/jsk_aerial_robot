#!/usr/bin/env python3
"""Onboard water-tunnel speed sweep with automatic local bag recording."""

import argparse
import json
import math
import os
import sys
import threading
import time

import rosbag
import rospy
from std_msgs.msg import String

# Catkin's devel-space executable relay sets __file__ to this source file.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from advance_teleop import Teleop


DEFAULT_SPEEDS = list(range(2, 15))
PERIOD = 0.02


def finite_number(value, name, minimum=0.0, positive=False):
    value = float(value)
    if not math.isfinite(value) or value < minimum or (positive and value == minimum):
        raise ValueError('%s must be finite and %s %s' %
                         (name, '>' if positive else '>=', minimum))
    return value


class BagWriter:
    """Serialize subscriber writes; retain .active files if finalization fails."""

    def __init__(self, path):
        self.path = path
        self.lock = threading.RLock()
        self.error = None
        os.makedirs(os.path.dirname(path), exist_ok=True)
        if os.path.exists(path):
            raise ValueError('Bag already exists: ' + path)
        # Exclusive reservation avoids truncating another acquisition.
        self.file = open(path + '.active', 'xb')
        try:
            self.bag = rosbag.Bag(self.file, 'w')
        except Exception:
            self.file.close()
            raise

    def write(self, topic, msg):
        with self.lock:
            if self.bag is None or self.error is not None:
                return
            try:
                self.bag.write(topic, msg, rospy.Time.now())
            except Exception as exc:
                self.error = exc

    def check(self):
        if self.error is not None:
            raise RuntimeError('Bag write failed: %s' % self.error)

    def close(self):
        with self.lock:
            if self.bag is None:
                return
            try:
                self.bag.close()
            finally:
                self.bag = None
                self.file.close()
            self.check()
            os.rename(self.path + '.active', self.path)


class RecordedPublisher:
    def __init__(self, publisher, writer):
        self.publisher = publisher
        self.writer = writer

    def publish(self, msg):
        self.publisher.publish(msg)
        self.writer.write(self.publisher.resolved_name, msg)

    def get_num_connections(self):
        return self.publisher.get_num_connections()


class ScanFish(Teleop):
    """Reuse advance_teleop without joystick, cmd_vel or its own timer."""

    def __init__(self, writer, variable_speed, max_speed):
        self.writer = writer
        self.lock = threading.RLock()
        self.feedback = {}
        self.max_speed = max_speed
        super().__init__(enable_inputs=False, start_timer=False)
        self.motor_vari_enable = variable_speed
        self.servo_cmd_pub = RecordedPublisher(self.servo_cmd_pub, writer)
        self.motor_cmd_pub = RecordedPublisher(self.motor_cmd_pub, writer)

    def _servoStateCallback(self, msg):
        self.writer.write(rospy.resolve_name('/servo/states'), msg)
        if msg.servos and math.isfinite(msg.servos[0].angle):
            with self.lock:
                super()._servoStateCallback(msg)
                self.feedback['servo'] = time.monotonic()

    def _motorStateCallback(self, msg):
        self.writer.write(rospy.resolve_name('/servo/extended_states'), msg)
        if msg.servos and math.isfinite(msg.servos[0].angle):
            with self.lock:
                super()._motorStateCallback(msg)
                self.feedback['motor'] = time.monotonic()

    def _imuCallback(self, msg):
        # Cruise does not need attitude; keep the raw IMU for analysis.
        self.writer.write(rospy.resolve_name('/imu'), msg)

    def motor_vari(self):
        variation = super().motor_vari()
        speed = self.motor_cruise_speed
        return max(-self.max_speed, min(self.max_speed, speed + variation)) - speed

    def ready(self, timeout):
        with self.lock:
            now = time.monotonic()
            return (all(now - self.feedback.get(key, -float('inf')) <= timeout
                        for key in ('servo', 'motor'))
                    and self.servo_cmd_pub.get_num_connections() > 0
                    and self.motor_cmd_pub.get_num_connections() > 0)

    def command(self, speed):
        with self.lock:
            self.motor_cruise_speed = speed
            self.auto_control_mode = False
            self.motor_pos_control = False
            self.auto_pattern = 'cruise' if speed else 'stop'
            if speed:
                self.pos_control(0, 2048.0, 1.0)
            else:
                # stop_auto() recenters the fish and can move it during mounting.
                self.servo_cmd[0] = 0.0
            self.servo_cmd[1] = speed
            self.publish_cmd()


class Scan:
    def __init__(self):
        if rospy.get_param('/use_sim_time', False):
            raise ValueError('Water-tunnel acquisition requires wall-clock ROS time')
        self.speeds = rospy.get_param('~speeds_pi', DEFAULT_SPEEDS)
        if not isinstance(self.speeds, list) or not self.speeds:
            raise ValueError('speeds_pi must be a nonempty list')
        self.speeds = [finite_number(x, 'speeds_pi', positive=True) for x in self.speeds]
        if max(self.speeds) > 14:
            raise ValueError('speeds_pi must not exceed 14 (motor limit: 14*pi rad/s)')
        self.settle = finite_number(rospy.get_param('~settle_seconds', 3.0), 'settle_seconds')
        self.measure = finite_number(rospy.get_param('~measure_seconds', 10.0),
                                     'measure_seconds', positive=True)
        self.baseline = finite_number(rospy.get_param('~baseline_seconds', 2.0), 'baseline_seconds')
        self.tail = finite_number(rospy.get_param('~tail_seconds', 2.0), 'tail_seconds', positive=True)
        self.ramp = finite_number(rospy.get_param('~ramp_down_seconds', 3.0),
                                  'ramp_down_seconds', positive=True)
        self.timeout = finite_number(rospy.get_param('~feedback_timeout', 1.0),
                                    'feedback_timeout', positive=True)
        self.variable = rospy.get_param('~motor_vari_enable', True)
        self.prepare = finite_number(rospy.get_param('~prepare_seconds', 30.0),
                                     'prepare_seconds', minimum=30.0)
        self.start_at = time.time() + self.prepare
        # Monotonic deadlines survive wall-clock adjustments during the trial.
        self.origin = time.monotonic() + self.prepare
        self.session = 'water_tunnel_%d' % int(self.start_at * 1000)
        directory = os.path.abspath(os.path.expanduser(rospy.get_param('~bag_dir', '~/ros/rosbag')))
        self.writer = BagWriter(os.path.join(directory, self.session + '.bag'))
        self.fish = None
        try:
            self.fish = ScanFish(self.writer, self.variable, 14 * math.pi)
            self.event('config', speeds_pi=self.speeds, settle_seconds=self.settle,
                       measure_seconds=self.measure, prepare_seconds=self.prepare,
                       baseline_seconds=self.baseline, tail_seconds=self.tail,
                       ramp_down_seconds=self.ramp,
                       motor_vari_enable=self.variable,
                       motor_limit_pi=14, motor_angle_ref=rospy.get_param('~motor_angle_ref', 708),
                       motor_vari_rate=rospy.get_param('~motor_vari_rate', 0.8),
                       motor_vari_min_rate=rospy.get_param('~motor_vari_min_rate', 0.05),
                       motor_vari_dec_speed=rospy.get_param('~motor_vari_dec_speed', 6 * math.pi),
                       motor_vari_speed=rospy.get_param('~motor_vari_speed', 10 * math.pi))
        except Exception:
            self.writer.close()
            raise

    def event(self, phase, **fields):
        fields.update(phase=phase, start_at=self.start_at,
                      session=self.session, elapsed=time.monotonic() - self.origin)
        self.writer.write('/water_tunnel/fish/status',
                          String(data=json.dumps(fields, sort_keys=True)))

    def ready(self):
        return self.fish.ready(self.timeout)

    def hold(self, phase, end, speed=0.0, index=-1, require_data=True):
        self.event(phase, step=index, speed_pi=speed / math.pi)
        rospy.loginfo('%s, step=%d, speed=%.1f*pi', phase, index, speed / math.pi)
        while time.monotonic() < end:
            if rospy.is_shutdown():
                raise RuntimeError('ROS shutdown interrupted the scan')
            self.writer.check()
            if require_data and not self.ready():
                raise RuntimeError('Fish feedback missing or stale')
            if self.fish:
                self.fish.command(speed)
            time.sleep(min(PERIOD, max(0.0, end - time.monotonic())))
        self.writer.check()

    def run(self):
        rospy.loginfo('Bag: %s', self.writer.path)
        rospy.loginfo('Preparation: %.1f seconds of zero velocity before the scan.', self.prepare)
        try:
            self.hold('prepare', self.origin, require_data=False)
            if not self.ready():
                raise RuntimeError('Fish data unavailable at end of preparation')
            deadline = self.origin + self.baseline
            self.hold('baseline', deadline)
            for index, multiple in enumerate(self.speeds):
                speed = multiple * math.pi
                deadline += self.settle
                self.hold('settle', deadline, speed, index)
                deadline += self.measure
                self.hold('measure', deadline, speed, index)
            self.ramp_down(deadline)
            deadline += self.ramp
            deadline += self.tail
            self.hold('stopped', deadline)
            self.event('complete')
        except Exception as exc:
            self.event('aborted', reason=str(exc))
            raise
        finally:
            # Zero velocity, never position recentering, on completion and errors.
            try:
                if self.fish:
                    for _ in range(5):
                        self.fish.command(0.0)
                        time.sleep(PERIOD)
            finally:
                self.writer.close()
                rospy.loginfo('Bag finalized: %s', self.writer.path)

    def ramp_down(self, start):
        initial = self.speeds[-1] * math.pi
        if self.fish:
            # publish_cmd saved the last phase-modulated motor speed here.
            initial = self.fish.servo_cmd[1]
            self.fish.motor_vari_enable = False
        self.event('ramp_down', speed_pi=initial / math.pi, duration=self.ramp)
        rospy.loginfo('Ramp down to zero over %.2f seconds', self.ramp)
        while time.monotonic() < start + self.ramp:
            if rospy.is_shutdown():
                raise RuntimeError('ROS shutdown during ramp down')
            self.writer.check()
            if not self.ready():
                raise RuntimeError('Fish feedback missing during ramp down')
            fraction = max(0.0, min(1.0, (time.monotonic() - start) / self.ramp))
            if self.fish:
                self.fish.command(initial * (1.0 - fraction))
            time.sleep(min(PERIOD, max(0.0, start + self.ramp - time.monotonic())))
        if self.fish:
            self.fish.command(0.0)
        self.writer.check()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args(rospy.myargv()[1:])
    rospy.init_node('water_tunnel_scan')
    try:
        Scan().run()
    except Exception as exc:
        rospy.logerr('Water tunnel scan failed: %s', exc)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
