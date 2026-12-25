#!/usr/bin/env python3
"""ROS joystick -> integrated Piper Euler targets (mm, degrees)."""
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float64MultiArray


# Keep headroom below the receiver's 2 mm / 2 deg hard checks.
TRACKING_LEAD = 1.7
LINEAR_SLOWDOWN_WIDTH = 0.35
YAW_SLOWDOWN_WIDTH = 0.7

# Shared /joy mode contract with piper_end_pose_node.
JOY_TOPIC = '/joy'
MODE_AXIS = 7
MODE_VALUE = -1.0
HEIGHT_AXIS = 5
HEIGHT_VALUE = 0.0
IDLE_AXIS = 4
JOY_DEADZONE = 0.05
JOY_TIMEOUT = 0.3


def tracking_scale(lead, slowdown_width, tracking_lead=TRACKING_LEAD):
    fraction = max(0., min(1., (tracking_lead - lead) / slowdown_width))
    return fraction * fraction * (3 - 2 * fraction)


def integrate(target, current, velocity, dt, lower, upper, tracking_lead=TRACKING_LEAD):
    """Integrate XYZ/RZ target, bounding tracking lead to avoid windup."""
    translation = [goal - actual for goal, actual in zip(target[:3], current[:3])]
    yaw = math.remainder(target[5] - current[5], 360.0)
    linear_width = (max(LINEAR_SLOWDOWN_WIDTH, 0.25 * tracking_lead)
                    if tracking_lead > TRACKING_LEAD else LINEAR_SLOWDOWN_WIDTH)
    yaw_width = (max(YAW_SLOWDOWN_WIDTH, 0.25 * tracking_lead)
                 if tracking_lead > TRACKING_LEAD else YAW_SLOWDOWN_WIDTH)
    linear_scale = (tracking_scale(math.hypot(*translation), linear_width, tracking_lead)
                    if sum(offset * speed for offset, speed in zip(translation, velocity)) > 0
                    else 1.)
    yaw_scale = tracking_scale(abs(yaw), yaw_width, tracking_lead) if yaw * velocity[3] > 0 else 1.
    bounded_velocity = [speed * linear_scale for speed in velocity[:3]]
    bounded_velocity.append(velocity[3] * yaw_scale)
    candidate = list(target)
    for index, speed, low, high in zip((0, 1, 2, 5), bounded_velocity, lower, upper):
        candidate[index] = max(low, min(high, target[index] + speed * dt))
    # Keep any admissible fraction of the requested XYZ step. Interpolate
    # along the step so the workspace and per-tick increment stay bounded.
    if math.dist(candidate[:3], current[:3]) > tracking_lead:
        fraction = 0.0
        if math.dist(target[:3], current[:3]) <= tracking_lead:
            high = 1.0
            delta = [candidate[i] - target[i] for i in range(3)]
            for _ in range(16):
                mid = (fraction + high) / 2
                point = [target[i] + mid * delta[i] for i in range(3)]
                if math.dist(point, current[:3]) <= tracking_lead:
                    fraction = mid
                else:
                    high = mid
        candidate[:3] = [a + fraction * (b - a)
                         for a, b in zip(target[:3], candidate[:3])]
    # Saturating translation must not stall an independent wrist request.
    yaw_error = math.remainder(candidate[5] - current[5], 360.0)
    if abs(yaw_error) > tracking_lead:
        bounded = candidate[5] - yaw_error + math.copysign(tracking_lead, yaw_error)
        candidate[5] = max(min(target[5], candidate[5]),
                           min(max(target[5], candidate[5]), bounded))
    return candidate


def ramp(previous, requested, dt, accelerations):
    return [old + max(-a*dt, min(a*dt, new-old))
            for old, new, a in zip(previous, requested, accelerations)]


def s_curve_step(previous_velocity, previous_acceleration, requested, dt,
                 accelerations, jerks, gain=25.0):
    """Jerk-limited velocity filter: a->a_des is bounded by jerk * dt.

    Acceleration is drawn toward a proportional velocity error (clamped by
    the acceleration limit), then velocity is integrated. This turns each
    start/release into an S-curve instead of a trapezoid with step changes
    in acceleration (which is felt as jerk).
    """
    velocity = []
    acceleration = []
    for v, a, target, a_max, j_max in zip(
            previous_velocity, previous_acceleration, requested, accelerations, jerks):
        a_desired = max(-a_max, min(a_max, gain * (target - v)))
        if j_max > 0:
            change = max(-j_max * dt, min(j_max * dt, a_desired - a))
            a_new = max(-a_max, min(a_max, a + change))
        else:
            a_new = a_desired
        v_new = v + a_new * dt
        if (target - v) * (v_new - target) > 0:
            v_new = target
            a_new = 0.0
        if abs(v_new - target) < 0.05 and abs(a_new) < max(1e-3, a_max * dt):
            v_new = target
            a_new = 0.0
        velocity.append(v_new)
        acceleration.append(a_new)
    return velocity, acceleration


class PiperJoyPoseNode(Node):
    def __init__(self):
        super().__init__('piper_joy_pose_node')
        defaults = {
            'enabled': False, 'joy_topic': JOY_TOPIC,
            'mode_axis': MODE_AXIS, 'mode_value': MODE_VALUE,
            'height_axis': HEIGHT_AXIS, 'height_value': HEIGHT_VALUE, 'idle_axis': IDLE_AXIS,
            'limit_relative_xyz': True,
            'travel': [100.0, 100.0, 100.0, 30.0],
            'axes': [2, 0, 1, 3], 'signs': [-1.0, 1.0, -1.0, 1.0],
            'speeds': [25.0, 25.0, 25.0, 5.0],
            'accelerations': [50.0, 50.0, 50.0, 30.0],
            'release_accelerations': [200.0, 200.0, 200.0, 120.0],
            'jerks': [0.0, 0.0, 0.0, 0.0],
            'release_jerks': [0.0, 0.0, 0.0, 0.0],
            'lower': [0.0, 0.0, 0.0, 0.0],
            'upper': [0.0, 0.0, 0.0, 0.0],
            'deadzone': JOY_DEADZONE, 'timeout': JOY_TIMEOUT, 'tracking_lead': TRACKING_LEAD,
            'rate': 50.0,
        }
        self.config = {name: self.declare_parameter(name, value).value
                       for name, value in defaults.items()}
        c = self.config
        for name in ('axes', 'signs', 'speeds', 'lower', 'upper', 'travel',
                     'accelerations', 'release_accelerations', 'jerks', 'release_jerks'):
            if len(c[name]) != 4:
                raise ValueError(f'{name} must contain X,Y,Z,RZ values')
        if (any(i < 0 for i in c['axes']) or min(c['mode_axis'], c['height_axis'], c['idle_axis']) < 0
                or not 0 <= c['deadzone'] < 1 or c['timeout'] <= 0
                or not all(math.isfinite(v) for key in
                           ('signs', 'speeds', 'lower', 'upper', 'travel', 'accelerations',
                            'release_accelerations', 'jerks', 'release_jerks') for v in c[key])
                or any(v < 0 for v in c['speeds'])):
            raise ValueError('Invalid joystick configuration')
        self.relative_limits = c['lower'] == [0.0] * 4 and c['upper'] == [0.0] * 4
        if any(v <= 0 for v in c['accelerations']):
            raise ValueError('accelerations must be positive')
        if any(v <= 0 for v in c['release_accelerations']):
            raise ValueError('release_accelerations must be positive')
        if any(v < 0 for v in c['jerks']) or any(v < 0 for v in c['release_jerks']):
            raise ValueError('jerks must be non-negative')
        if any(v <= 0 for v in c['travel']):
            raise ValueError('travel must be positive')
        if not math.isfinite(c['tracking_lead']) or c['tracking_lead'] <= 0:
            raise ValueError('tracking_lead must be positive')
        if not math.isfinite(c['rate']) or c['rate'] <= 0:
            raise ValueError('rate must be positive')
        if not self.relative_limits and any(a >= b for a, b in zip(c['lower'], c['upper'])):
            raise ValueError('Configure explicit lower/upper software limits before enabling')
        self.max_axis = max([c['mode_axis'], c['height_axis'], c['idle_axis']]
                            + list(c['axes']))
        self.ready = False
        self.ready_time = float("-inf")
        self.stop_sent = False
        self.limits_anchored = False
        self.current = self.target = None
        self.pose_time = self.joy_time = float('-inf')
        self.smoothed_velocity = [0.0] * 4
        self.smoothed_acceleration = [0.0] * 4
        self.velocity = [0.0] * 4
        self.active = False
        self.neutral_required = True
        self.tick_time = time.monotonic()
        self.create_subscription(Joy, c['joy_topic'], self.on_joy, qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, '/piper/current_pose_euler', self.on_pose, 1)
        self.create_subscription(Bool, '/piper/teleop_ready', self.on_ready, 1)
        self.create_subscription(Bool, '/piper/teleop_target_rejected', self.on_rejected, 1)
        self.stop_publisher = self.create_publisher(Bool, '/piper/teleop_stop', 1)
        self.publisher = self.create_publisher(Float64MultiArray, '/piper/teleop_target_pose_euler', 1)
        self.create_timer(1.0 / float(c['rate']), self.tick)
        self.get_logger().info('Piper joystick ready; enabled=' + str(c['enabled']))

    def reset_motion(self):
        self.target = None
        self.smoothed_velocity = [0.0] * 4
        self.smoothed_acceleration = [0.0] * 4

    def signal_stop(self):
        if not self.stop_sent:
            self.stop_publisher.publish(Bool(data=True))
            self.stop_sent = True

    def on_rejected(self, msg):
        if msg.data:
            self.reset_motion()

    def on_ready(self, msg):
        if not msg.data or not self.ready:
            self.stop()
        self.ready = msg.data
        self.ready_time = time.monotonic()

    def stop(self):
        self.reset_motion()
        self.neutral_required = True
        self.limits_anchored = False
        self.signal_stop()

    def on_pose(self, msg):
        if len(msg.data) == 6 and all(math.isfinite(v) for v in msg.data):
            self.current = list(msg.data)
            if self.limits_anchored and self.relative_limits:
                lower, upper = self.config['lower'][3], self.config['upper'][3]
                center = (lower + upper) / 2
                self.current[5] = center + math.remainder(self.current[5] - center, 360.0)
            self.pose_time = time.monotonic()

    def on_joy(self, msg):
        c = self.config
        if (len(msg.axes) <= self.max_axis
                or not all(math.isfinite(v) for v in msg.axes)):
            self.active = False
            self.stop()
            return
        self.joy_time = time.monotonic()
        active = (c['enabled']
                  and abs(msg.axes[c['mode_axis']] - c['mode_value']) < 0.1
                  and abs(msg.axes[c['height_axis']] - c['height_value']) < 0.1
                  and msg.axes[c['idle_axis']] != 1.0)
        if not active and self.active:
            self.stop()
        if active and not self.active:
            self.target = None
            self.neutral_required = True
            self.limits_anchored = False
        self.active = active
        self.velocity = []
        for axis, sign, speed in zip(c['axes'], c['signs'], c['speeds']):
            value = max(-1.0, min(1.0, msg.axes[axis]))
            value = (math.copysign((abs(value) - c['deadzone']) /
                     (1 - c['deadzone']), value) if abs(value) > c['deadzone'] else 0.0)
            self.velocity.append(value * sign * speed)

    def tick(self):
        now = time.monotonic()
        c = self.config
        period = 1.0 / float(c.get('rate', 50.0))
        dt = min(now - self.tick_time, period)
        self.tick_time = now
        if (not self.active or now - self.joy_time > c['timeout']
                or now - self.pose_time > c['timeout']):
            if self.active or self.target is not None:
                self.stop()
            return
        if not self.ready or now - self.ready_time > c['timeout']:
            self.stop()
            return
        if self.neutral_required:
            if any(self.velocity):
                return
            self.neutral_required = False
            self.stop_sent = False
        if not self.limits_anchored:
            if self.relative_limits:
                travel = c['travel'] if c['limit_relative_xyz'] else [math.inf] * 3 + [c['travel'][3]]
                c['lower'] = [self.current[i] - d for i, d in zip((0, 1, 2, 5), travel)]
                c['upper'] = [self.current[i] + d for i, d in zip((0, 1, 2, 5), travel)]
            if any(not lo <= self.current[i] <= hi
                   for i, lo, hi in zip((0, 1, 2, 5), c['lower'], c['upper'])):
                return  # Never snap an out-of-bounds current pose to a limit.
            self.limits_anchored = True
        accelerating = any(self.velocity)
        if not accelerating and not any(abs(v) > 1e-9 for v in self.smoothed_velocity):
            # Neutral is not a Cartesian motion request. Cancel the old teleop
            # target without resetting the session's workspace or neutral latch.
            self.signal_stop()
            self.reset_motion()
            return
        if self.target is None:
            if any(not lo <= self.current[i] <= hi
                   for i, lo, hi in zip((0, 1, 2, 5), c['lower'], c['upper'])):
                return
            # Hold roll and pitch at the measured values for this gesture.
            self.target = list(self.current)
        if accelerating:
            accel = c['accelerations']
            jerk = c['jerks']
        else:
            # Release: decelerate smoothly instead of cancelling the target at
            # once; this removes the stop-start jerking on short key presses.
            accel = c['release_accelerations']
            jerk = c['release_jerks']
        if any(v > 0 for v in jerk):
            self.smoothed_velocity, self.smoothed_acceleration = s_curve_step(
                self.smoothed_velocity, self.smoothed_acceleration,
                self.velocity, dt, accel, jerk)
        else:
            self.smoothed_velocity = ramp(
                self.smoothed_velocity, self.velocity, dt, accel)
            self.smoothed_acceleration = [0.0] * 4
        if not accelerating:
            self.smoothed_velocity = [
                0.0 if abs(v) < 1e-6 else v for v in self.smoothed_velocity]
            if not any(abs(v) > 1e-9 for v in self.smoothed_velocity):
                self.signal_stop()
                self.reset_motion()
                return
        self.target = integrate(self.target, self.current, self.smoothed_velocity, dt,
                                c['lower'], c['upper'], c['tracking_lead'])
        self.stop_sent = False
        self.stop_publisher.publish(Bool(data=False))
        self.publisher.publish(Float64MultiArray(data=self.target))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PiperJoyPoseNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
