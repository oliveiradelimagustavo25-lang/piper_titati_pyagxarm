"""Ruckig Velocity online joint planner for the MOVE_J teleop path."""
import math
from typing import NamedTuple

from ruckig import (
    ControlInterface,
    DurationDiscretization,
    InputParameter,
    OutputParameter,
    Result,
    Ruckig,
    Synchronization,
)


DIRECT = 'direct'
RUCKIG_VELOCITY = 'ruckig_velocity'
RUCKIG_POSITION = 'ruckig_position'
PLANNER_CHOICES = (DIRECT, RUCKIG_VELOCITY, RUCKIG_POSITION)
SYNCHRONIZATION_MODES = {
    'time': Synchronization.Time,
    'time_if_necessary': Synchronization.TimeIfNecessary,
    'phase': Synchronization.Phase,
    'none': Synchronization.No,
}
DEFAULT_SYNCHRONIZATION = 'time'
TARGET_STOP_MARGIN_DEG = 0.01
TRACKING_GAIN_PER_S = 5.0


class PlannerConfigurationError(ValueError):
    """Invalid planner configuration."""


class PlannerSafetyError(RuntimeError):
    """The planner produced an invalid or unsafe state."""


class PlannedJointState(NamedTuple):
    position: tuple
    velocity: tuple
    acceleration: tuple


def validate_limit_vector(name, values):
    """Validate one six-joint positive limit vector."""
    if isinstance(values, (str, bytes)) or not hasattr(values, '__len__') or len(values) != 6:
        raise PlannerConfigurationError(f'{name} must contain six values')
    limits = []
    for value in values:
        if isinstance(value, bool):
            raise PlannerConfigurationError(f'{name} values must be finite and positive')
        try:
            numeric = float(value)
        except (TypeError, ValueError) as exc:
            raise PlannerConfigurationError(
                f'{name} values must be finite and positive') from exc
        if not math.isfinite(numeric) or numeric <= 0:
            raise PlannerConfigurationError(f'{name} values must be finite and positive')
        limits.append(numeric)
    return limits


def directional_braking_distance(velocity, acceleration, max_acceleration, max_jerk):
    """Conservative distance travelled along the positive direction before rest.

    The velocity interface bounds acceleration and jerk but not velocity, so a
    supervised stop is checked against this bound before every update. For a
    zero initial acceleration this is the standard jerk-limited stopping
    distance bound ``v^2/(2a) + v*a/(2j)``, which is also an upper bound for
    the unsaturated two-jerk-arc stop. Positive initial acceleration is charged
    as an additional ramp before braking begins.
    """
    v = max(0.0, float(velocity))
    a = max(0.0, float(acceleration))
    if v == 0.0 and a == 0.0:
        return 0.0
    ramp_time = a / max_jerk
    ramp_distance = v * ramp_time + a * ramp_time * ramp_time / 3.0
    peak_velocity = v + a * a / (2.0 * max_jerk)
    return (ramp_distance
            + peak_velocity * peak_velocity / (2.0 * max_acceleration)
            + peak_velocity * max_acceleration / (2.0 * max_jerk))


def safe_joint_window(measured_position, joint_window, tracking_lead_deg):
    """Combine the joint command window with a braking-aware tracking-lead window."""
    if not math.isfinite(tracking_lead_deg) or tracking_lead_deg <= 0:
        raise PlannerConfigurationError('tracking lead must be finite and positive')
    if len(measured_position) != 6 or len(joint_window) != 6:
        raise PlannerConfigurationError('Expected six joints and six windows')
    lead_margin = 0.05 * tracking_lead_deg
    lower = []
    upper = []
    for measured, (joint_low, joint_high) in zip(measured_position, joint_window):
        if (not math.isfinite(measured) or not math.isfinite(joint_low)
                or not math.isfinite(joint_high) or joint_low > joint_high):
            raise PlannerSafetyError('Invalid joint window')
        joint_margin = min(0.05, 0.05 * (joint_high - joint_low))
        low = max(joint_low + joint_margin,
                  measured - tracking_lead_deg + lead_margin)
        high = min(joint_high - joint_margin,
                   measured + tracking_lead_deg - lead_margin)
        if low > high:
            # A tight joint window takes precedence; keep the measured point.
            low = high = min(max(measured, joint_low), joint_high)
        lower.append(low)
        upper.append(high)
    return lower, upper


def max_velocity_for_braking_distance(distance, max_acceleration, max_jerk):
    """Largest zero-acceleration speed whose stop bound fits in ``distance``."""
    if distance <= 0.0:
        return 0.0
    c = max_acceleration * max_acceleration / max_jerk
    return max(0.0, (-c + math.sqrt(c * c + 8.0 * max_acceleration * distance)) / 2.0)


def shape_target_velocity(target_position, planned_position, planned_velocity,
                          planned_acceleration, safe_lower, safe_upper,
                          max_velocity, max_acceleration, max_jerk, dt):
    """Compute velocity-interface targets with self-clamping and braking limits.

    The Velocity interface does not limit speed, so target velocity magnitude is
    clamped to ``max_velocity`` and shaped to a jerk-limited stopping profile
    towards the local IK target. Separate guards reserve room to brake before the
    tracking-lead and joint-command bounds.
    """
    targets = []
    for i in range(6):
        if safe_lower[i] > safe_upper[i]:
            raise PlannerSafetyError(f'Planner window is empty on J{i + 1}')
        error = target_position[i] - planned_position[i]
        distance = max(0.0, abs(error) - TARGET_STOP_MARGIN_DEG)
        # With delayed feedback, chasing each moving IK point at the braking
        # limit can alternate between acceleration and a full stop. Approach
        # proportionally (0.2 s time constant), never above the braking limit.
        allowed = min(
            TRACKING_GAIN_PER_S * distance,
            max_velocity[i],
            max_velocity_for_braking_distance(
                distance, max_acceleration[i], max_jerk[i]))
        forward_stop = directional_braking_distance(
            planned_velocity[i], planned_acceleration[i],
            max_acceleration[i], max_jerk[i])
        reverse_stop = directional_braking_distance(
            -planned_velocity[i], -planned_acceleration[i],
            max_acceleration[i], max_jerk[i])
        if error > 0:
            desired = allowed if forward_stop < distance else 0.0
        elif error < 0:
            desired = -allowed if reverse_stop < distance else 0.0
        else:
            desired = 0.0
        reserve = max_velocity[i] * dt
        if safe_upper[i] - planned_position[i] <= forward_stop + reserve:
            desired = min(desired, 0.0)
        if planned_position[i] - safe_lower[i] <= reverse_stop + reserve:
            desired = max(desired, 0.0)
        targets.append(desired)
    return targets


def _six_finite(name, values):
    if len(values) != 6:
        raise PlannerSafetyError(f'{name} must contain six values')
    result = []
    for value in values:
        numeric = float(value)
        if not math.isfinite(numeric):
            raise PlannerSafetyError(f'{name} contains a non-finite value')
        result.append(numeric)
    return result


class RuckigVelocityJointPlanner:
    """Persistent six-joint Ruckig Velocity controller.

    Planned position, velocity and acceleration are inherited from the previous
    update. The Ruckig Velocity interface does not enforce ``max_velocity``, so
    target velocities are clamped here before every update.
    """

    def __init__(self, max_velocity, max_acceleration, max_jerk, dt,
                 synchronization=DEFAULT_SYNCHRONIZATION):
        self.max_velocity = validate_limit_vector(
            'ruckig_max_velocity_deg_s', max_velocity)
        self.max_acceleration = validate_limit_vector(
            'ruckig_max_acceleration_deg_s2', max_acceleration)
        self.max_jerk = validate_limit_vector(
            'ruckig_max_jerk_deg_s3', max_jerk)
        if isinstance(dt, bool) or not math.isfinite(float(dt)) or float(dt) <= 0:
            raise PlannerConfigurationError('Planner dt must be finite and positive')
        if synchronization not in SYNCHRONIZATION_MODES:
            raise PlannerConfigurationError(
                f'Unknown ruckig_synchronization: {synchronization!r}')
        self.dt = float(dt)
        self.synchronization = synchronization
        self._otg = Ruckig(6, self.dt)
        self._input = InputParameter(6)
        self._input.control_interface = ControlInterface.Velocity
        self._input.synchronization = SYNCHRONIZATION_MODES[synchronization]
        self._input.duration_discretization = DurationDiscretization.Continuous
        self._input.target_acceleration = [0.0] * 6
        self._input.max_velocity = list(self.max_velocity)
        self._input.max_acceleration = list(self.max_acceleration)
        self._input.max_jerk = list(self.max_jerk)
        self._output = OutputParameter(6)
        self.position = None
        self.velocity = None
        self.acceleration = None

    def reset(self):
        self._otg.reset()
        self.position = None
        self.velocity = None
        self.acceleration = None

    def step(self, target_position, measured_position, safe_lower, safe_upper):
        target = _six_finite('target_position', target_position)
        measured = _six_finite('measured_position', measured_position)
        lower = _six_finite('safe_lower', safe_lower)
        upper = _six_finite('safe_upper', safe_upper)
        if self.position is None:
            self.position = tuple(measured)
            self.velocity = (0.0,) * 6
            self.acceleration = (0.0,) * 6
        if self.velocity is None or self.acceleration is None:
            raise PlannerSafetyError('Incomplete Ruckig state')
        target_velocities = shape_target_velocity(
            target, self.position, self.velocity, self.acceleration,
            lower, upper, self.max_velocity, self.max_acceleration,
            self.max_jerk, self.dt)

        # Soften speed increases from staircase-like IK feedback. Never delay
        # braking, a lower speed limit, or a reversal with this filter.
        alpha = self.dt / (.030 + self.dt)
        for i, (old, requested) in enumerate(zip(self.velocity, target_velocities)):
            if old * requested >= 0 and abs(requested) > abs(old):
                target_velocities[i] = old + alpha * (requested - old)

        inp = self._input
        inp.current_position = list(self.position)
        inp.current_velocity = list(self.velocity)
        inp.current_acceleration = list(self.acceleration)
        inp.target_position = list(self.position)
        inp.target_velocity = list(target_velocities)
        result = self._otg.update(inp, self._output)
        if result != Result.Working and result != Result.Finished:
            raise PlannerSafetyError(f'Ruckig velocity update failed: {result}')

        position = [float(v) for v in self._output.new_position]
        velocity = [float(v) for v in self._output.new_velocity]
        acceleration = [float(a) for a in self._output.new_acceleration]
        for i in range(6):
            if (not math.isfinite(position[i]) or not math.isfinite(velocity[i])
                    or not math.isfinite(acceleration[i])):
                raise PlannerSafetyError('Ruckig returned a non-finite state')
            if abs(velocity[i]) > self.max_velocity[i] + 1e-3:
                raise PlannerSafetyError(
                    f'Ruckig J{i + 1} velocity {velocity[i]:.3f} deg/s exceeds '
                    f'limit {self.max_velocity[i]:.3f} deg/s')
            if abs(acceleration[i]) > self.max_acceleration[i] + 1e-3:
                raise PlannerSafetyError(
                    f'Ruckig J{i + 1} acceleration {acceleration[i]:.3f} deg/s^2 '
                    f'exceeds limit {self.max_acceleration[i]:.3f} deg/s^2')
            if (abs(acceleration[i] - self.acceleration[i])
                    > self.max_jerk[i] * self.dt + 1e-3):
                raise PlannerSafetyError(
                    f'Ruckig J{i + 1} jerk exceeds {self.max_jerk[i]:.3f} deg/s^3')

        self.position = tuple(position)
        self.velocity = tuple(velocity)
        self.acceleration = tuple(acceleration)
        return PlannedJointState(self.position, self.velocity, self.acceleration)


class RuckigPositionJointPlanner:
    """Persistent six-joint Ruckig Position controller for continuous teleop.

    Uses Ruckig's native Position control interface with Continuous duration
    discretization so velocity, acceleration and jerk limits are enforced
    directly without discrete duration-rounding ripple. Every step plans a
    jerk-limited trajectory ending at zero velocity inside the safe window.
    """

    def __init__(self, max_velocity, max_acceleration, max_jerk, dt,
                 synchronization=DEFAULT_SYNCHRONIZATION):
        self.max_velocity = validate_limit_vector(
            'ruckig_max_velocity_deg_s', max_velocity)
        self.max_acceleration = validate_limit_vector(
            'ruckig_max_acceleration_deg_s2', max_acceleration)
        self.max_jerk = validate_limit_vector(
            'ruckig_max_jerk_deg_s3', max_jerk)
        if isinstance(dt, bool) or not math.isfinite(float(dt)) or float(dt) <= 0:
            raise PlannerConfigurationError('Planner dt must be finite and positive')
        if synchronization not in SYNCHRONIZATION_MODES:
            raise PlannerConfigurationError(
                f'Unknown ruckig_synchronization: {synchronization!r}')
        self.dt = float(dt)
        self.synchronization = synchronization
        self._otg = Ruckig(6, self.dt)
        self._input = InputParameter(6)
        self._input.control_interface = ControlInterface.Position
        self._input.synchronization = SYNCHRONIZATION_MODES[synchronization]
        self._input.duration_discretization = DurationDiscretization.Continuous
        self._input.target_velocity = [0.0] * 6
        self._input.target_acceleration = [0.0] * 6
        self._input.max_velocity = list(self.max_velocity)
        self._input.max_acceleration = list(self.max_acceleration)
        self._input.max_jerk = list(self.max_jerk)
        self._output = OutputParameter(6)
        self.position = None
        self.velocity = None
        self.acceleration = None

    def reset(self):
        self._otg.reset()
        self.position = None
        self.velocity = None
        self.acceleration = None

    def step(self, target_position, measured_position, safe_lower, safe_upper):
        target = _six_finite('target_position', target_position)
        measured = _six_finite('measured_position', measured_position)
        lower = _six_finite('safe_lower', safe_lower)
        upper = _six_finite('safe_upper', safe_upper)
        for i in range(6):
            if lower[i] > upper[i]:
                raise PlannerSafetyError(f'Planner window is empty on J{i + 1}')
        if self.position is None:
            self.position = tuple(measured)
            self.velocity = (0.0,) * 6
            self.acceleration = (0.0,) * 6
        if self.velocity is None or self.acceleration is None:
            raise PlannerSafetyError('Incomplete Ruckig state')

        clamped_target = [
            min(max(t, lo), hi) for t, lo, hi in zip(target, lower, upper)]

        inp = self._input
        inp.current_position = list(self.position)
        inp.current_velocity = list(self.velocity)
        inp.current_acceleration = list(self.acceleration)
        inp.target_position = clamped_target
        result = self._otg.update(inp, self._output)
        if result != Result.Working and result != Result.Finished:
            raise PlannerSafetyError(f'Ruckig position update failed: {result}')

        position = [float(v) for v in self._output.new_position]
        velocity = [float(v) for v in self._output.new_velocity]
        acceleration = [float(a) for a in self._output.new_acceleration]
        for i in range(6):
            if (not math.isfinite(position[i]) or not math.isfinite(velocity[i])
                    or not math.isfinite(acceleration[i])):
                raise PlannerSafetyError('Ruckig returned a non-finite state')
            if abs(velocity[i]) > self.max_velocity[i] + 1e-3:
                raise PlannerSafetyError(
                    f'Ruckig J{i + 1} velocity {velocity[i]:.3f} deg/s exceeds '
                    f'limit {self.max_velocity[i]:.3f} deg/s')
            if abs(acceleration[i]) > self.max_acceleration[i] + 1e-3:
                raise PlannerSafetyError(
                    f'Ruckig J{i + 1} acceleration {acceleration[i]:.3f} deg/s^2 '
                    f'exceeds limit {self.max_acceleration[i]:.3f} deg/s^2')
            if (abs(acceleration[i] - self.acceleration[i])
                    > self.max_jerk[i] * self.dt + 1e-3):
                raise PlannerSafetyError(
                    f'Ruckig J{i + 1} jerk exceeds {self.max_jerk[i]:.3f} deg/s^3')

        self.position = tuple(position)
        self.velocity = tuple(velocity)
        self.acceleration = tuple(acceleration)
        return PlannedJointState(self.position, self.velocity, self.acceleration)
