"""Independent, passive SocketCAN freshness monitor; never transmits."""
import multiprocessing as mp
import socket
import struct
import time

ALTERNATE_IDS = tuple(range(0x3A0, 0x3A8))
FRAME_IDS = tuple(range(0x2A1, 0x2A8)) + tuple(range(0x261, 0x267)) + ALTERNATE_IDS
FRAME_INDEX = {can_id: index for index, can_id in enumerate(FRAME_IDS)}
CAN_FILTER_MASK = 0xC00007FF
CAN_FRAME_FORMAT = '=IB3x8s'


def can_filter(ids):
    return b''.join(struct.pack('=II', can_id, CAN_FILTER_MASK) for can_id in ids)


def unpack_can_frame(frame):
    return struct.unpack(CAN_FRAME_FORMAT, frame)


def stale_frames(last_seen, ids, now, timeout=.5, error=False):
    return [i for i in ids if error or now - last_seen.get(i, float('-inf')) > timeout]


def _listen(channel, seen, first_seen, counts, max_gaps, failure, stop_event):
    sock = None
    try:
        sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, can_filter(FRAME_IDS))
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024 * 1024)
        sock.bind((channel,))
        sock.settimeout(.05)
        while not stop_event.is_set():
            try:
                frame = sock.recv(16)
            except socket.timeout:
                continue
            can_id, size, _ = unpack_can_frame(frame)
            if size != 8 or can_id not in FRAME_INDEX:
                continue
            index = FRAME_INDEX[can_id]
            now = time.monotonic()
            with seen.get_lock():
                old = seen[index]
                if old > 0:
                    max_gaps[index] = max(max_gaps[index], now - old)
                if old == 0:
                    first_seen[index] = now
                seen[index] = now
                counts[index] += 1
    except OSError:
        failure.value = 1
    finally:
        if sock is not None:
            sock.close()


class FeedbackHealth:
    def __init__(self, channel):
        ctx = mp.get_context('spawn')
        self.seen = ctx.Array('d', len(FRAME_IDS))
        self.first_seen = ctx.Array('d', len(FRAME_IDS), lock=False)
        self.counts = ctx.Array('Q', len(FRAME_IDS), lock=False)
        self.max_gaps = ctx.Array('d', len(FRAME_IDS), lock=False)
        self.failure = ctx.Value('i', 0)
        self.stop_event = ctx.Event()
        self.process = ctx.Process(target=_listen, args=(
            channel, self.seen, self.first_seen, self.counts, self.max_gaps, self.failure, self.stop_event),
            daemon=True, name='piper_can_monitor')
        self.process.start()

    def snapshot(self):
        with self.seen.get_lock():
            return {i: self.seen[n] for n, i in enumerate(FRAME_IDS) if self.seen[n] > 0}

    def stale_ids(self, ids, timeout=.5):
        if not self.is_healthy():
            return list(ids)
        now = time.monotonic()
        with self.seen.get_lock():
            return [i for i in ids
                    if i not in FRAME_INDEX or self.seen[FRAME_INDEX[i]] <= 0
                    or now - self.seen[FRAME_INDEX[i]] > timeout]

    def groups_seen_within(self, groups, timeout=.5):
        """Return True when every id group has at least one recent frame."""
        now = time.monotonic()
        with self.seen.get_lock():
            return all(any(self.seen[FRAME_INDEX[i]] > 0
                           and now - self.seen[FRAME_INDEX[i]] < timeout
                           for i in group if i in FRAME_INDEX)
                       for group in groups)

    def is_healthy(self):
        return self.failure.value == 0 and self.process.is_alive()

    def diagnostics(self, ids):
        now = time.monotonic()
        with self.seen.get_lock():
            return {hex(i): {'age': round(now-self.seen[n], 3) if self.seen[n] else None,
                             'first_monotonic_s': self.first_seen[n] or None,
                             'last_monotonic_s': self.seen[n] or None,
                             'count': self.counts[n], 'max_gap': round(self.max_gaps[n], 3)}
                    for n, i in enumerate(FRAME_IDS) if i in ids}

    def close(self):
        self.stop_event.set()
        self.process.join(timeout=1)
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(timeout=1)
