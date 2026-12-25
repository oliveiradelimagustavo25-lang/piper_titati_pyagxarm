"""Offline only: fake CAN, fake Joy sink, Qt offscreen, no ROS node."""
from types import SimpleNamespace as NS

import pytest

import recover_can as recovery


def test_check_and_manual_recovery(monkeypatch):
    states = iter([('3A', [1, 2]), ('3A', [1, 2]), ('3A', [1, 2]),
                   ('3A', []), ('2A', [])])
    monkeypatch.setattr(recovery, 'observe', lambda *_: next(states))
    monkeypatch.setattr(recovery, 'time', NS(sleep=lambda _: None))
    sent = []
    bus = NS(send=lambda frame, timeout: sent.append((frame.arbitration_id, frame.data.hex())))
    recovery.recover(bus)
    assert not sent
    recovery.recover(bus, lambda: True)
    assert sent == [(0x471, '0701000000000000'), (0x470, 'fc00000000000000')]


def test_recovery_never_switches_without_disabled_feedback(monkeypatch):
    sent = []
    bus = NS(send=lambda frame, timeout: sent.append(frame.arbitration_id))
    monkeypatch.setattr(recovery, 'observe', lambda *_: ('3A', [3]))
    monkeypatch.setattr(recovery, 'time', NS(sleep=lambda _: None))
    with pytest.raises(RuntimeError, match='未确认'):
        recovery.recover(bus, lambda: False)
    assert not sent
    with pytest.raises(RuntimeError, match='全部失能'):
        recovery.recover(bus, lambda: True)
    assert sent == [0x471]
    monkeypatch.setattr(recovery, 'observe', lambda *_: ('2A', [3]))
    recovery.recover(bus, lambda: True)
    assert sent == [0x471]


@pytest.mark.parametrize('problem', ['ok', 'mixed', 'missing', 'fault', 'competing', 'stale'])
def test_can_observation(monkeypatch, problem):
    frames = []
    ids = list(recovery.ALTERNATE) + list(recovery.DRIVES)
    if problem == 'mixed':
        ids.append(0x2A1)
    if problem == 'missing':
        ids.remove(0x265)
    if problem == 'competing':
        ids.append(0x155)
    for fid in ids * 4:
        data = bytearray(8)
        if fid == 0x261:
            data[5] = 4 if problem == 'fault' else 64
        frames.append(recovery.can.Message(timestamp=9. if problem == 'stale' else 10.,
                                           arbitration_id=fid, data=data, is_extended_id=False))
    bus = NS(recv=lambda _: frames.pop())
    monkeypatch.setattr(recovery, 'time', NS(time=lambda: 10., monotonic=lambda: 0. if frames else 1.))
    if problem == 'ok':
        assert recovery.observe(bus, .5) == ('3A', [1])
    else:
        with pytest.raises(RuntimeError):
            recovery.observe(bus, .5)


def test_hold_events(monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    from PyQt5.QtCore import QEvent, Qt
    from PyQt5.QtGui import QKeyEvent
    from PyQt5.QtWidgets import QApplication
    from hold_keyboard import HoldWindow
    from keyboard_joy_bridge import MOVE_KEYS, joy_axes

    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(QApplication, 'queryKeyboardModifiers', lambda: Qt.KeyboardModifier.ShiftModifier)
    sent = []
    node = NS(mode=False, key=None, publish_joy=lambda: sent.append(joy_axes(node.key, node.mode, .3)))
    window = HoldWindow(node, MOVE_KEYS)
    window.show()
    app.processEvents()

    def key(code, pressed=True, shift=False, repeat=False):
        event = QKeyEvent(QEvent.Type.KeyPress if pressed else QEvent.Type.KeyRelease, code,
                          Qt.KeyboardModifier.ShiftModifier if shift else Qt.KeyboardModifier.NoModifier, '', repeat)
        app.sendEvent(window, event)

    key(Qt.Key.Key_M)
    key(Qt.Key.Key_Q)
    assert node.mode and node.key is None
    key(Qt.Key.Key_Shift, shift=True)
    key(Qt.Key.Key_Q, shift=True)
    for _ in range(30):
        key(Qt.Key.Key_Q, False, True, True)
        key(Qt.Key.Key_Q, True, True, True)
        window.tick()
    assert all(axes[1] == -.3 and axes[7] == -1. for axes in sent)
    key(Qt.Key.Key_Q, False, True)
    assert node.key is None
    key(Qt.Key.Key_W, shift=True)
    assert node.key == 'w'
    key(Qt.Key.Key_Shift, False)
    assert node.key is None
    key(Qt.Key.Key_Shift, shift=True)
    key(Qt.Key.Key_W, shift=True)
    key(Qt.Key.Key_S, shift=True)
    assert node.key is None
    key(Qt.Key.Key_Shift, False)
    key(Qt.Key.Key_Shift, shift=True)
    key(Qt.Key.Key_W, shift=True)
    monkeypatch.setattr(QApplication, 'queryKeyboardModifiers', lambda: Qt.KeyboardModifier.NoModifier)
    window.tick()
    assert node.key is None and node.mode
    window.clearFocus()
    app.processEvents()
    assert node.key is None and not node.mode
    window.close()


def test_hold_timer_starts_disarmed(monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    from hold_keyboard import run_hold
    sent = []
    node = NS(mode=False, key=None, publish_joy=lambda: sent.append((node.mode, node.key)))
    run_hold(node, {'q': (1, -1.)}, 50., lambda: len(sent) < 3)
    assert sent == [(False, None)] * 3
