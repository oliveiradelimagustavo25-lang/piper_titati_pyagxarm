#!/usr/bin/env python3
"""Keyboard -> /joy bridge for PiPER teleop (no physical gamepad).

Publishes sensor_msgs/msg/Joy at a fixed rate so the existing
piper_joy_pose_node / piper_end_pose_node chain is reused unchanged.

Keys:
  m       enter arm mode (axes[7] = -1.0)
  x       exit arm mode (axes[7] = 0.0) and release
  space   release movement (keeps current mode)
  --mode latch: movement key toggles continuous motion, press again/space stops
  --mode hold: focused desktop window; hold Shift then a direction, Esc quits
  w/s     +X / -X
  a/d     +Y / -Y
  q/e     +Z / -Z
  c/z     +RZ / -RZ
  Ctrl-C  quit

In pulse mode a movement key is held for --pulse seconds because a terminal
cannot report key-up reliably. In latch mode a movement key toggles continuous
motion (press again or space to stop), which avoids repeated start/stop.
"""
import argparse
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

# key -> (axis index, value sign) at full strength
MOVE_KEYS = {
    'w': (2, -1.0),  # +X
    's': (2, 1.0),   # -X
    'a': (0, 1.0),   # +Y
    'd': (0, -1.0),  # -Y
    'q': (1, -1.0),  # +Z
    'e': (1, 1.0),   # -Z
    'c': (3, 1.0),   # +RZ
    'z': (3, -1.0),  # -RZ
}


def joy_axes(move_key, mode, strength):
    axes = [0.0] * 8
    if move_key in MOVE_KEYS:
        index, sign = MOVE_KEYS[move_key]
        axes[index] = sign * strength
    axes[4] = 0.0
    axes[5] = 0.0
    axes[7] = -1.0 if mode else 0.0
    return axes


class KeyboardJoyBridge(Node):
    def __init__(self, strength, pulse, rate, joy_topic, latch=False):
        super().__init__('keyboard_joy_bridge')
        self.pub = self.create_publisher(Joy, joy_topic, 10)
        self.strength = strength
        self.pulse = pulse
        self.latch = latch
        self.mode = False
        self.key = None
        self.key_until = 0.0
        self.create_timer(1.0 / rate, self.publish_joy)

    def publish_joy(self):
        msg = Joy()
        msg.axes = joy_axes(self.key, self.mode, self.strength)
        msg.buttons = []
        self.pub.publish(msg)

    def read_key(self):
        if select.select([sys.stdin], [], [], 0)[0]:
            ch = sys.stdin.read(1)
            if ch == 'm':
                self.mode = True
            elif ch == 'x':
                self.mode = False
                self.key = None
            elif ch == ' ':
                self.key = None
            elif ch in MOVE_KEYS:
                if self.latch:
                    self.key = None if self.key == ch else ch
                else:
                    self.key = ch
                    self.key_until = time.monotonic() + self.pulse
        if (not self.latch and self.key is not None
                and time.monotonic() >= self.key_until):
            self.key = None


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--strength', type=float, default=0.2,
                        help='axis magnitude in [0.05, 1.0] (default 0.2)')
    parser.add_argument('--pulse', type=float, default=0.3,
                        help='seconds a movement key stays held (default 0.3)')
    parser.add_argument('--rate', type=float, default=50.0,
                        help='Joy publish rate in Hz (default 50)')
    parser.add_argument('--joy-topic', default='/joy', help='Joy topic (default /joy)')
    parser.add_argument('--mode', choices=('pulse', 'latch', 'hold'), default='pulse',
                        help='pulse: timed; latch: toggle; hold: Shift + direction in Qt window')
    args = parser.parse_args()
    if not 0.05 <= args.strength <= 1.0:
        parser.error('--strength must be within [0.05, 1.0]')
    if args.pulse <= 0 or args.rate <= 0:
        parser.error('--pulse and --rate must be positive')

    if args.mode == 'hold':
        if args.rate != 50:
            parser.error('hold uses a fixed 50 Hz input rate')

    rclpy.init()
    node = KeyboardJoyBridge(args.strength, args.pulse, args.rate, args.joy_topic,
                             latch=args.mode == 'latch')
    old = None
    fd = None
    try:
        if args.mode == 'hold':
            from hold_keyboard import run_hold
            run_hold(node, MOVE_KEYS, args.rate, rclpy.ok)
            return
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        tty.setcbreak(fd)
        print('m=enter mode, x=exit mode, space=release, '
              'wasd/qe/cz=move, Ctrl-C=quit', 'mode=' + args.mode, flush=True)
        while rclpy.ok():
            node.read_key()
            rclpy.spin_once(node, timeout_sec=0.005)
    except KeyboardInterrupt:
        pass
    finally:
        if old is not None and fd is not None:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
        # Leave arm mode explicitly so the receiver stops accepting targets.
        node.mode = False
        node.key = None
        for _ in range(5):
            if not rclpy.ok():
                break
            node.publish_joy()
            time.sleep(0.02)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
