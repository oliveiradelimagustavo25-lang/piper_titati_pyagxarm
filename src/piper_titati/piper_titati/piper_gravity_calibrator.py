"""Receive-only passive CAN static gravity-torque sampler and payload fitter.

Never transmits on SocketCAN and never commands the arm. Run it alongside safe
MOVE_J teleoperation (or while the arm holds static poses) to verify bare-arm
and gripper gravity models and fit custom payload mass/CoM before enabling MIT.
"""
import argparse
import json
import math
import socket
import struct
import sys
import time

import numpy as np

from .feedback_health import can_filter, unpack_can_frame
from .gravity_model import (
    PiperGravityModel,
    evaluate_gravity_samples,
    fit_payload_from_samples,
)
from .runtime_paths import write_state_record


# Match pyAgxArm 1.0.0 V189 high-speed torque decoding: current_A * k * b * c.
TORQUE_K = (1.18125, 1.18125, 1.18125, 0.9576, 0.9576, 0.9576)
TORQUE_B = (4.0, 4.0, 4.0, 1.0, 1.0, 1.0)
TORQUE_C = (1.0, 1.0, 1.0, 0.813252, 0.813252, 0.813252)
TORQUE_SCALES = tuple(k * b * c for k, b, c in zip(TORQUE_K, TORQUE_B, TORQUE_C))
JOINT_FRAME_IDS = (0x2A5, 0x2A6, 0x2A7)
HIGH_SPD_FRAME_IDS = tuple(range(0x251, 0x257))
ALL_CALIBRATION_IDS = JOINT_FRAME_IDS + HIGH_SPD_FRAME_IDS


def decode_calibration_frame(can_id, data):
    """Decode one passive 8-byte PiPER joint or high-speed motor feedback frame."""
    if len(data) != 8:
        return None
    if 0x2A5 <= can_id <= 0x2A7:
        pair = (can_id - 0x2A5) * 2
        a, b = struct.unpack('>ii', data)
        return ('joints', pair, a / 1000.0, b / 1000.0)
    if 0x251 <= can_id <= 0x256:
        idx = can_id - 0x251
        vel_mrad, cur_ma, _ = struct.unpack('>hhi', data)
        vel_deg_s = math.degrees(vel_mrad * 1e-3)
        current_a = cur_ma * 1e-3
        torque_nm = current_a * TORQUE_SCALES[idx]
        return ('motor', idx, vel_deg_s, current_a, torque_nm)
    return None


def capture_static_sample(can_name, duration_s=0.5, max_speed_deg_s=1.5):
    """Listen passively on SocketCAN for ``duration_s`` and average static feedback."""
    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    try:
        sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, can_filter(ALL_CALIBRATION_IDS))
        sock.settimeout(0.2)
        sock.bind((can_name,))
        joints_buf = [[] for _ in range(6)]
        torque_buf = [[] for _ in range(6)]
        speed_buf = [[] for _ in range(6)]
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            try:
                raw = sock.recv(16)
            except socket.timeout:
                continue
            can_id, dlc, data = unpack_can_frame(raw)
            if dlc != 8:
                continue
            parsed = decode_calibration_frame(can_id, data)
            if parsed is None:
                continue
            if parsed[0] == 'joints':
                _, pair, first_deg, second_deg = parsed
                joints_buf[pair].append(first_deg)
                joints_buf[pair + 1].append(second_deg)
            else:
                _, idx, vel_deg_s, _, torque_nm = parsed
                speed_buf[idx].append(abs(vel_deg_s))
                torque_buf[idx].append(torque_nm)
    finally:
        sock.close()

    missing = [
        f'J{i + 1}' for i in range(6)
        if not joints_buf[i] or not torque_buf[i]
    ]
    if missing:
        raise RuntimeError(
            f'Missing passive CAN feedback on {can_name} for {", ".join(missing)} '
            '(check that can0 is UP and the arm is powered)')
    peak_speed = max(max(buf) for buf in speed_buf)
    if peak_speed > max_speed_deg_s:
        raise RuntimeError(
            f'Arm is still moving (peak speed {peak_speed:.2f} deg/s > '
            f'{max_speed_deg_s:.2f} deg/s); hold still and retry')
    return {
        'joints_deg': [round(float(np.mean(buf)), 3) for buf in joints_buf],
        'measured_nm': [round(float(np.mean(buf)), 4) for buf in torque_buf],
        'peak_speed_deg_s': round(float(peak_speed), 3),
        'frame_counts': [min(len(j), len(t)) for j, t in zip(joints_buf, torque_buf)],
    }


def analyze_stage(stage, samples, include_gripper=None):
    """Evaluate or fit static samples for bare / gripper / camera stages."""
    if stage == 'bare':
        gripper = False if include_gripper is None else include_gripper
        model = PiperGravityModel(payload_mass_kg=0.0, scale=1.0, include_gripper=gripper)
        return {
            'stage': stage,
            'include_gripper': gripper,
            'metrics': evaluate_gravity_samples(samples, model),
            'recommended_yaml': {
                'mit_include_gripper': gripper,
                'mit_payload_mass_kg': 0.0,
                'mit_payload_com_up_m': 0.0,
                'mit_payload_com_axial_m': 0.0,
                'mit_payload_com_lateral_m': 0.0,
            },
        }
    if stage == 'gripper':
        gripper = True if include_gripper is None else include_gripper
        model = PiperGravityModel(payload_mass_kg=0.0, scale=1.0, include_gripper=gripper)
        return {
            'stage': stage,
            'include_gripper': gripper,
            'metrics': evaluate_gravity_samples(samples, model),
            'recommended_yaml': {
                'mit_include_gripper': gripper,
                'mit_payload_mass_kg': 0.0,
                'mit_payload_com_up_m': 0.0,
                'mit_payload_com_axial_m': 0.0,
                'mit_payload_com_lateral_m': 0.0,
            },
        }
    if stage == 'camera':
        gripper = True if include_gripper is None else include_gripper
        fit = fit_payload_from_samples(samples, include_gripper=gripper)
        return {
            'stage': stage,
            'include_gripper': gripper,
            'fit': fit,
            'recommended_yaml': {
                'mit_include_gripper': gripper,
                'mit_payload_mass_kg': fit['payload_mass_kg'],
                'mit_payload_com_up_m': fit['com_up_m'],
                'mit_payload_com_axial_m': fit['com_axial_m'],
                'mit_payload_com_lateral_m': fit['com_lateral_m'],
            },
        }
    raise ValueError(f'Unknown stage: {stage}')


def format_report(report):
    """Format a human-readable calibration report and teleop.yaml snippet."""
    lines = [f"=== Static Gravity Calibration Report ({report['stage']}) ==="]
    if 'metrics' in report:
        m = report['metrics']
        lines.append(f"Samples: {m['count']}")
        lines.append(f"Per-joint RMSE (N*m):     {m['rmse_nm']}")
        lines.append(f"Per-joint max abs (N*m):  {m['max_abs_nm']}")
        lines.append(f"Per-joint mean bias:      {m['mean_bias_nm']}")
        lines.append(f"Empirical scale (meas/mod): {m['empirical_scale']}")
    else:
        fit = report['fit']
        lines.append(f"Samples: {fit['after_metrics']['count']} (include_gripper={fit['include_gripper']})")
        lines.append(
            f"Fitted camera payload: mass={fit['payload_mass_kg']:.4f} kg, "
            f"up={fit['com_up_m']:.4f} m, axial={fit['com_axial_m']:.4f} m, "
            f"lateral={fit['com_lateral_m']:.4f} m (cond={fit['condition_number']})")
        lines.append(f"RMSE before payload (N*m): {fit['before_metrics']['rmse_nm']}")
        lines.append(f"RMSE after payload (N*m):  {fit['after_metrics']['rmse_nm']}")
        lines.append(f"Max abs after (N*m):       {fit['after_metrics']['max_abs_nm']}")
        lines.append(f"Empirical scale after:     {fit['after_metrics']['empirical_scale']}")
    lines.append('--- Paste into config/teleop.yaml (piper_end_pose_node.ros__parameters) ---')
    for key, val in report['recommended_yaml'].items():
        yaml_val = str(val).lower() if isinstance(val, bool) else val
        lines.append(f'    {key}: {yaml_val}')
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='Passive SocketCAN static gravity sampler & payload calibrator (receive-only).')
    parser.add_argument('--can', default='can0', help='SocketCAN interface (default: can0)')
    parser.add_argument(
        '--stage', choices=('bare', 'gripper', 'camera'), required=True,
        help='Hardware configuration being verified/calibrated.')
    parser.add_argument(
        '--no-gripper', action='store_true',
        help='For --stage camera, specify that the official gripper is NOT mounted.')
    parser.add_argument(
        '--duration', type=float, default=0.5,
        help='Averaging window per static sample in seconds (default: 0.5).')
    parser.add_argument(
        '--max-speed', type=float, default=1.5,
        help='Reject sample if any joint speed exceeds this deg/s threshold (default: 1.5).')
    parser.add_argument(
        '--replay', default=None,
        help='Offline replay of a previously saved JSON sample file (never opens CAN).')
    args = parser.parse_args(argv)

    include_gripper = False if args.no_gripper else None
    if args.replay:
        with open(args.replay, 'r', encoding='utf-8') as infile:
            saved = json.load(infile)
        samples = saved['samples']
        report = analyze_stage(args.stage, samples, include_gripper=include_gripper)
        print(format_report(report))
        return 0

    preview_model = PiperGravityModel(
        payload_mass_kg=0.0, scale=1.0,
        include_gripper=(args.stage != 'bare' and not args.no_gripper))
    samples = []
    print(f'Passive CAN gravity calibrator on {args.can} (stage={args.stage}, receive-only).')
    print('Move the arm safely in MOVE_J, pause 1s at each pose, then press [Enter] to sample.')
    print('Commands: [Enter]=record sample, d=delete last, f=finish & save, q=quit without saving.')

    while True:
        try:
            cmd = input(f'[samples={len(samples)}] > ').strip().lower()
        except (EOFError, KeyboardInterrupt):
            cmd = 'f' if samples else 'q'
        if cmd == 'q':
            print('Exited without saving.')
            return 0
        if cmd == 'd':
            if samples:
                removed = samples.pop()
                print(f'Removed last sample at joints_deg={removed["joints_deg"]}')
            else:
                print('No samples to delete.')
            continue
        if cmd == 'f':
            if not samples:
                print('No samples collected.')
                return 1
            if args.stage == 'camera' and len(samples) < 2:
                print('Collect at least 2 distinct poses (recommend 6-8) before finishing camera fit.')
                continue
            report = analyze_stage(args.stage, samples, include_gripper=include_gripper)
            path = write_state_record(
                f'gravity-cal-{args.stage}',
                {'can': args.can, 'samples': samples, 'report': report})
            print(format_report(report))
            print(f'Saved samples and report to: {path}')
            return 0
        if cmd != '':
            print('Unknown command. Use [Enter], d, f, or q.')
            continue
        try:
            sample = capture_static_sample(
                args.can, duration_s=args.duration, max_speed_deg_s=args.max_speed)
        except Exception as exc:
            print(f'Sample rejected: {exc}', file=sys.stderr)
            continue
        samples.append(sample)
        pred = [round(v, 3) for v in preview_model.raw_torques_deg(sample['joints_deg'])]
        meas = [round(v, 3) for v in sample['measured_nm']]
        print(
            f'#{len(samples)} joints={sample["joints_deg"]} '
            f'meas_Nm={meas} base_model_Nm={pred} peak_spd={sample["peak_speed_deg_s"]} deg/s')


if __name__ == '__main__':
    raise SystemExit(main())
