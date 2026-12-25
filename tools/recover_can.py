#!/usr/bin/env python3
"""Manual PiPER can0 recovery. No SDK initialization, enable or motion commands."""
import argparse
from collections import Counter
import sys
import time

import can
from piper_titati.runtime_paths import acquire_interface_lock

DRIVES = range(0x261, 0x267)
STANDARD = range(0x2A1, 0x2A9)
ALTERNATE = range(0x3A0, 0x3A8)


def observe(bus, duration):
    # Only use frames received since this phase began, not queued pre-disable data.
    start, end = time.time(), time.monotonic() + duration
    counts, last, flags = Counter(), {}, {}
    while time.monotonic() < end:
        frame = bus.recv(.02)
        if frame is None or frame.timestamp < start:
            continue
        fid = frame.arbitration_id
        if frame.is_error_frame or 0x150 <= fid <= 0x15F or fid in (0x470, 0x471):
            raise RuntimeError(f'总线错误或其他控制帧 {fid:#x}')
        if fid not in DRIVES and fid not in STANDARD and fid not in ALTERNATE:
            continue
        if frame.is_extended_id or frame.is_remote_frame or len(frame.data) != 8:
            raise RuntimeError(f'无效反馈 {fid:#x}')
        counts[fid] += 1
        last[fid] = frame.timestamp
        if fid in DRIVES:
            value = frame.data[5]
            if value & 0xBC or flags.setdefault(fid, value & 0x40) != value & 0x40:
                raise RuntimeError(f'驱动故障或使能状态变化 {fid:#x}: {value:#x}')
    now = time.time()

    def fresh(ids):
        return all(counts[i] >= 3 and 0 <= now - last[i] < .1 for i in ids)

    if not fresh(DRIVES):
        raise RuntimeError('六轴驱动反馈不完整或过期')
    if fresh(STANDARD) and not any(counts[i] for i in ALTERNATE):
        family = '2A'
    elif fresh(ALTERNATE) and not any(counts[i] for i in STANDARD):
        family = '3A'
    else:
        raise RuntimeError('反馈族混杂、缺失或过期')
    enabled = [i - 0x260 for i in DRIVES if flags[i]]
    print(f'{family} 反馈，已使能轴：{enabled or "无"}')
    return family, enabled


def recover(bus, confirm=None):
    family, enabled = observe(bus, .5)
    if family == '2A' or confirm is None:
        print('未发送任何指令。')
        return
    if not confirm():
        raise RuntimeError('未确认，未发送指令')
    # Recheck after the operator prompt. No retries or automatic re-enable.
    if observe(bus, .5) != (family, enabled):
        raise RuntimeError('确认期间设备状态变化')
    if enabled:
        bus.send(can.Message(arbitration_id=0x471, is_extended_id=False,
                             data=bytes.fromhex('0701000000000000')), timeout=.05)
        print('已请求六轴失能，等待实测反馈。')
        time.sleep(.25)
    family, enabled = observe(bus, .5)
    if enabled:
        raise RuntimeError('未确认六轴全部失能，不切换模式')
    if family == '3A':
        bus.send(can.Message(arbitration_id=0x470, is_extended_id=False,
                             data=bytes.fromhex('fc00000000000000')), timeout=.05)
        print('已请求恢复输出臂模式，等待实测反馈。')
        time.sleep(.6)
    if observe(bus, 2.) != ('2A', []):
        raise RuntimeError('未确认标准反馈及六轴失能')
    print('恢复验证通过：2A1–2A8 正常，无 3A，六轴失能。保持支撑，不自动重启。')


def confirm_recovery():
    return input('失能可能导致坠落！确认已可靠支撑、无人接近、急停可用、已退出控制与键盘，'
                 'can0 仅连接目标 PiPER。输入 RECOVER 失能并恢复：') == 'RECOVER'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--recover', action='store_true', help='确认后失能并恢复，默认仅检查')
    args = parser.parse_args()
    if args.recover and not sys.stdin.isatty():
        parser.error('恢复必须在交互终端确认')
    try:
        with acquire_interface_lock(), can.Bus(interface='socketcan', channel='can0') as bus:
            recover(bus, confirm_recovery if args.recover else None)
    except (RuntimeError, OSError, can.CanError, EOFError, KeyboardInterrupt) as exc:
        sys.exit(f'已中止：{exc}。保持机械臂支撑，勿假定已失能或恢复。')


if __name__ == '__main__':
    main()
