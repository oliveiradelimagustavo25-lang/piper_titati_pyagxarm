"""Analytical PiPER gravity-torque model and static calibration helpers."""
import math
import numpy as np


# Official agx_arm_description/agx_arm_urdf/piper/urdf/piper_description.urdf
# Joint origins (xyz in metres, rpy in radians); all six revolute axes are local +Z.
PIPER_JOINT_ORIGINS = (
    ((0.0, 0.0, 0.123), (0.0, 0.0, 0.0)),
    ((0.0, 0.0, 0.0), (1.5707963, -0.1357866, -3.1415926)),
    ((0.28503, 0.0, 0.0), (0.0, 0.0, -1.7938494)),
    ((-0.02198, -0.25075, 0.0), (1.5707963, 0.0, 0.0)),
    ((0.0, 0.0, 0.0), (-1.5707963, 0.0, 0.0)),
    ((8.8259e-5, -0.091, 0.0), (1.5707963, 0.0, 0.0)),
)

# Link masses (kg) and centre-of-mass offsets in each link frame (metres).
PIPER_LINK_INERTIALS = (
    (0.71, (0.00032, -0.00041, -0.00348)),
    (1.16, (0.21852, -0.00861, 0.00126)),
    (0.50, (-0.01999, -0.14808, -0.00053)),
    (0.38, (0.00013, -0.00076, -0.00394)),
    (0.383, (0.00018, -0.06104, -0.00227)),
    (0.016554, (0.001349, 0.0, -0.003450)),
)

# Official PiPER gripper inertials from piper_control URDF (link6 frame, metres):
# gripper_base (0.45 kg) + link7 (0.025 kg) + link8 (0.025 kg) = 0.50 kg total.
PIPER_GRIPPER_PARTS = (
    (0.45, ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
     (-0.000183807162235591, 8.05033155577911e-05, 0.0321436689908876)),
    (0.025, ((0.0, 0.0, 0.1358), (1.5707963267948966, 0.0, 0.0)),
     (0.00065123185041968, -0.0491929869131989, 0.00972258769184025)),
    (0.025, ((0.0, 0.0, 0.1358), (1.5707963267948966, 0.0, -3.141592653589793)),
     (0.000651231850419722, -0.0491929869131991, 0.00972258769184024)),
)

GRAVITY_WORLD = np.array([0.0, 0.0, -9.81], dtype=float)


def _rot_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def _joint_tf(xyz, rpy, angle_rad):
    t = np.eye(4)
    cq, sq = math.cos(angle_rad), math.sin(angle_rad)
    rz_q = np.array([[cq, -sq, 0.0], [sq, cq, 0.0], [0.0, 0.0, 1.0]])
    t[:3, :3] = _rot_rpy(*rpy) @ rz_q
    t[:3, 3] = xyz
    return t


def _precompute_gripper_link6_points():
    points = []
    for mass, (xyz, rpy), local_com in PIPER_GRIPPER_PARTS:
        tf = _joint_tf(xyz, rpy, 0.0)
        com_link6 = tf @ np.array([*local_com, 1.0], dtype=float)
        points.append((mass, com_link6))
    return tuple(points)


PIPER_GRIPPER_LINK6_POINTS = _precompute_gripper_link6_points()


def _forward_chain(joints_deg):
    if len(joints_deg) != 6 or any(not math.isfinite(v) for v in joints_deg):
        raise ValueError('Expected six finite joint angles in degrees')
    t = np.eye(4)
    joint_pos = []
    joint_axis = []
    link_com = []
    link_mass = []
    for (xyz, rpy), angle_deg, (mass, com) in zip(
            PIPER_JOINT_ORIGINS, joints_deg, PIPER_LINK_INERTIALS):
        t = t @ _joint_tf(xyz, rpy, math.radians(angle_deg))
        joint_pos.append(t[:3, 3].copy())
        joint_axis.append(t[:3, 2].copy())
        link_com.append((t @ np.array([*com, 1.0], dtype=float))[:3])
        link_mass.append(mass)
    return t, joint_pos, joint_axis, link_com, link_mass


def payload_regressor(joints_deg):
    """Return 6x4 matrix A mapping [m, m*cx, m*cy, m*cz] in link6 to joint gravity torques."""
    t_link6, joint_pos, joint_axis, _, _ = _forward_chain(joints_deg)
    p6 = t_link6[:3, 3]
    r6 = t_link6[:3, :3]
    a = np.zeros((6, 4), dtype=float)
    for i in range(6):
        z = joint_axis[i]
        a[i, 0] = -float(np.dot(z, np.cross(p6 - joint_pos[i], GRAVITY_WORLD)))
        for col in range(3):
            a[i, col + 1] = -float(np.dot(z, np.cross(r6[:, col], GRAVITY_WORLD)))
    return a


class PiperGravityModel:
    """Compute static gravity-compensation torques (N*m) for horizontal PiPER.

    At zero joints, link6's local axes map to world as:
      -x_link6 -> +Z (up), +y_link6 -> +Y (left), +z_link6 -> +X (forward/axial).
    So a payload mounted ``com_up_m`` above the flange, ``com_axial_m`` forward
    along the flange axis, and ``com_lateral_m`` to the left has link6 CoM
    ``(-com_up_m, com_lateral_m, com_axial_m)``.
    """

    def __init__(self, payload_mass_kg=0.6, com_up_m=0.090, com_axial_m=0.010,
                 com_lateral_m=0.0, scale=0.85, signs=(1.0,) * 6,
                 max_torque_nm=(1.0, 6.0, 7.0, 2.0, 2.5, 1.0),
                 include_gripper=False, joint_scales=(1.0,) * 6,
                 torque_offsets_nm=(0.0,) * 6):
        for name, val in (
            ('payload_mass_kg', payload_mass_kg),
            ('com_up_m', com_up_m),
            ('com_axial_m', com_axial_m),
            ('com_lateral_m', com_lateral_m),
            ('scale', scale),
        ):
            if isinstance(val, bool) or not math.isfinite(float(val)):
                raise ValueError(f'{name} must be finite')
        if not isinstance(include_gripper, bool):
            raise ValueError('mit_include_gripper must be a bool')
        if float(payload_mass_kg) < 0.0:
            raise ValueError('payload_mass_kg must be non-negative')
        if not 0.0 <= float(scale) <= 1.2:
            raise ValueError('mit_gravity_scale must be within [0.0, 1.2]')
        if len(signs) != 6 or any(s not in (-1.0, 1.0) for s in signs):
            raise ValueError('mit_torque_signs must contain six values of +1.0 or -1.0')
        if (len(joint_scales) != 6
                or any(isinstance(v, bool) or not math.isfinite(float(v))
                       or not 0.0 <= float(v) <= 2.0 for v in joint_scales)):
            raise ValueError('mit_joint_torque_scales must contain six values within [0.0, 2.0]')
        if (len(torque_offsets_nm) != 6
                or any(isinstance(v, bool) or not math.isfinite(float(v))
                       or abs(float(v)) > 2.0 for v in torque_offsets_nm)):
            raise ValueError('mit_torque_offsets_nm must contain six values within [-2.0, 2.0]')
        if (len(max_torque_nm) != 6
                or any(isinstance(v, bool) or not math.isfinite(float(v)) or float(v) <= 0.0
                       for v in max_torque_nm)):
            raise ValueError('mit_max_torque_nm must contain six positive values')

        self.include_gripper = include_gripper
        self.payload_mass_kg = float(payload_mass_kg)
        self.payload_com_link6 = np.array(
            [-float(com_up_m), float(com_lateral_m), float(com_axial_m), 1.0],
            dtype=float)
        self.scale = float(scale)
        self.signs = [float(s) for s in signs]
        self.joint_scales = [float(v) for v in joint_scales]
        self.torque_offsets_nm = [float(v) for v in torque_offsets_nm]
        self.max_torque_nm = [float(v) for v in max_torque_nm]

    def raw_torques_deg(self, joints_deg):
        """Physical joint-side gravity torques (N*m) for six joint angles in deg."""
        t_link6, joint_pos, joint_axis, link_com, link_mass = _forward_chain(joints_deg)
        extra_points = []
        if self.include_gripper:
            for mass, com_link6 in PIPER_GRIPPER_LINK6_POINTS:
                extra_points.append((mass, (t_link6 @ com_link6)[:3]))
        if self.payload_mass_kg > 0.0:
            extra_points.append((self.payload_mass_kg, (t_link6 @ self.payload_com_link6)[:3]))

        torques = []
        for i in range(6):
            total = 0.0
            for k in range(i, 6):
                r = link_com[k] - joint_pos[i]
                total += -float(np.dot(joint_axis[i], np.cross(r, link_mass[k] * GRAVITY_WORLD)))
            for mass, pos in extra_points:
                r = pos - joint_pos[i]
                total += -float(np.dot(joint_axis[i], np.cross(r, mass * GRAVITY_WORLD)))
            torques.append(self.signs[i] * total)
        return torques

    def torques_deg(self, joints_deg, ramp=1.0):
        """Scaled and safely clamped MIT feedforward torques (N*m)."""
        if isinstance(ramp, bool) or not math.isfinite(float(ramp)) or not 0.0 <= float(ramp) <= 1.0:
            raise ValueError('ramp must be within [0.0, 1.0]')
        effective_scale = self.scale * float(ramp)
        if effective_scale == 0.0:
            return [0.0] * 6
        raw = self.raw_torques_deg(joints_deg)
        return [
            max(-limit, min(limit, effective_scale * (j_scale * tau + offset)))
            for tau, j_scale, offset, limit in zip(
                raw, self.joint_scales, self.torque_offsets_nm, self.max_torque_nm)
        ]


def check_gravity_sign_agreement(measured_torques, model_torques, threshold_nm=0.3):
    """Verify measured static holding torques agree in sign with the model."""
    if len(measured_torques) != 6 or len(model_torques) != 6:
        raise ValueError('Expected six measured and six model torques')
    mismatches = []
    for idx, (meas, mod) in enumerate(zip(measured_torques, model_torques), 1):
        if abs(meas) >= threshold_nm and abs(mod) >= threshold_nm and meas * mod < 0.0:
            mismatches.append(f'J{idx}(measured={meas:+.3f}, model={mod:+.3f})')
    if mismatches:
        raise RuntimeError(
            'MIT gravity torque sign mismatch before entry: '
            + ', '.join(mismatches)
            + '; flip the corresponding entry in mit_torque_signs before retrying')


def evaluate_gravity_samples(samples, model):
    """Compare measured static torques against a PiperGravityModel."""
    if not samples:
        raise ValueError('At least one static sample is required')
    measured = np.array([s['measured_nm'] for s in samples], dtype=float)
    predicted = np.array([model.raw_torques_deg(s['joints_deg']) for s in samples], dtype=float)
    errors = measured - predicted
    rmse = np.sqrt(np.mean(errors ** 2, axis=0))
    max_abs = np.max(np.abs(errors), axis=0)
    mean_bias = np.mean(errors, axis=0)
    empirical_scale = []
    for j in range(6):
        denom = float(np.dot(predicted[:, j], predicted[:, j]))
        if denom > 0.1:
            empirical_scale.append(round(float(np.dot(predicted[:, j], measured[:, j]) / denom), 3))
        else:
            empirical_scale.append(None)
    return {
        'count': len(samples),
        'rmse_nm': [round(float(v), 3) for v in rmse],
        'max_abs_nm': [round(float(v), 3) for v in max_abs],
        'mean_bias_nm': [round(float(v), 3) for v in mean_bias],
        'empirical_scale': empirical_scale,
    }


def fit_payload_from_samples(samples, include_gripper=False, ridge=1e-4,
                             fit_joints=(1, 2, 3, 4, 5)):
    """Fit link6 point payload [mass, com_up, com_axial, com_lateral] by linear least squares."""
    if len(samples) < 2:
        raise ValueError('Need at least 2 static poses to fit payload parameters')
    base_model = PiperGravityModel(
        payload_mass_kg=0.0, scale=1.0, include_gripper=include_gripper)
    rows = []
    rhs = []
    for sample in samples:
        q = sample['joints_deg']
        meas = np.asarray(sample['measured_nm'], dtype=float)
        base_tau = np.asarray(base_model.raw_torques_deg(q), dtype=float)
        reg = payload_regressor(q)
        for j in fit_joints:
            rows.append(reg[j])
            rhs.append(meas[j] - base_tau[j])
    a = np.asarray(rows, dtype=float)
    b = np.asarray(rhs, dtype=float)
    # Solve (A^T A + ridge * diag(0, 1, 1, 1)) theta = A^T b so unexcited CoM axes stay near 0.
    ata = a.T @ a
    reg_mat = np.diag([0.0, ridge, ridge, ridge])
    theta = np.linalg.solve(ata + reg_mat, a.T @ b)
    svals = np.linalg.svd(a, compute_uv=False)
    cond = float(svals[0] / svals[-1]) if svals[-1] > 1e-12 else float('inf')

    mass = max(0.0, float(theta[0]))
    if mass > 1e-3:
        cx, cy, cz = float(theta[1] / mass), float(theta[2] / mass), float(theta[3] / mass)
        com_up_m = -cx
        com_lateral_m = cy
        com_axial_m = cz
    else:
        com_up_m = 0.0
        com_lateral_m = 0.0
        com_axial_m = 0.0

    fitted_model = PiperGravityModel(
        payload_mass_kg=mass,
        com_up_m=com_up_m,
        com_axial_m=com_axial_m,
        com_lateral_m=com_lateral_m,
        scale=1.0,
        include_gripper=include_gripper,
    )
    return {
        'include_gripper': include_gripper,
        'payload_mass_kg': round(mass, 4),
        'com_up_m': round(com_up_m, 4),
        'com_axial_m': round(com_axial_m, 4),
        'com_lateral_m': round(com_lateral_m, 4),
        'condition_number': round(cond, 2) if math.isfinite(cond) else None,
        'before_metrics': evaluate_gravity_samples(samples, base_model),
        'after_metrics': evaluate_gravity_samples(samples, fitted_model),
    }
