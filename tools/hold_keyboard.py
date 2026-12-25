"""Focused Qt keyboard input. Never read global keyboard events or grab devices."""
import time

from PyQt5.QtCore import QFileSystemWatcher, Qt, QTimer
from PyQt5.QtWidgets import QApplication, QLabel


class HoldWindow(QLabel):
    def __init__(self, node, move_keys):
        super().__init__()
        self.node = node
        self.keys = {ord(k.upper()): k for k in move_keys}
        self.shift = False
        self.last_tick = time.monotonic()
        self.setWindowTitle('PiPER B · HOLD')
        self.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.setMinimumSize(540, 200)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.refresh()
        # Stop on local input-device topology changes, including USB removal.
        self.devices = QFileSystemWatcher(self)
        if not self.devices.addPath('/dev/input'):
            raise RuntimeError('无法监测 /dev/input，拒绝启动 hold')
        self.devices.directoryChanged.connect(self.disarm)

    def refresh(self):
        status = (self.node.key or '空闲') if self.node.mode else '未进档'
        self.setText(f'输入：{status}（非机械臂反馈）\n\n'
                     'M 进档并自动回零 · X 退档 · Esc 退出\n'
                     '就绪后按住 Shift + 一个方向键：W/S  A/D  Q/E  C/Z\n'
                     '松键或空格释放输入 · 失焦退档 · 停发不等于急停')

    def disarm(self):
        self.node.mode = False
        self.node.key = None
        self.shift = False
        self.refresh()

    def focusOutEvent(self, ev):
        self.disarm()
        super().focusOutEvent(ev)

    def keyPressEvent(self, ev):
        if ev.isAutoRepeat():
            return
        code = ev.key()
        modifiers = int(ev.modifiers())
        if code == Qt.Key.Key_Escape:
            self.disarm()
            self.close()
        elif code == Qt.Key.Key_X or modifiers & ~int(Qt.KeyboardModifier.ShiftModifier):
            self.disarm()
        elif code == Qt.Key.Key_M and not self.shift and not modifiers:
            self.node.mode = True
        elif code == Qt.Key.Key_Shift and self.node.mode:
            self.shift = True
        elif (code in self.keys and self.shift and modifiers == Qt.KeyboardModifier.ShiftModifier
              and self.node.mode and self.node.key is None):
            self.node.key = self.keys[code]
        else:
            self.node.key = None
            self.shift = False
        self.refresh()

    def keyReleaseEvent(self, a0):
        event = a0
        if event.isAutoRepeat():
            return
        if event.key() == Qt.Key.Key_Shift:
            self.shift = False
            self.node.key = None
        elif self.keys.get(event.key()) == self.node.key:
            self.node.key = None
        self.refresh()

    def tick(self):
        now = time.monotonic()
        if not self.isActiveWindow() or not self.hasFocus() or now - self.last_tick > .1:
            self.disarm()
        # Recover a missed Shift release even if the GUI missed its key event.
        if self.shift and QApplication.queryKeyboardModifiers() != Qt.KeyboardModifier.ShiftModifier:
            self.node.key = None
            self.shift = False
            self.refresh()
        self.last_tick = now
        self.node.publish_joy()


def run_hold(node, move_keys, rate, ok):
    app = QApplication([])
    window = HoldWindow(node, move_keys)
    window.show()
    timer = QTimer(window)
    timer.setTimerType(Qt.TimerType.PreciseTimer)
    timer.timeout.connect(lambda: window.tick() if ok() else app.quit())
    timer.start(round(1000 / rate))
    app.exec_()
