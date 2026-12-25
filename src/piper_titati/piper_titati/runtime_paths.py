"""Own the shared interface lock and persistent evidence outside the package."""
import fcntl
import json
import os
from pathlib import Path
import time

LEGACY_LOCK = Path('/home/robot/piper_test/.piper_interface.lock')


def state_directory():
    xdg_state = Path(os.environ.get('XDG_STATE_HOME', ''))
    root = xdg_state if xdg_state.is_absolute() else Path.home() / '.local' / 'state'
    return root / 'piper_titati'


def interface_lock_path():
    # The currently deployed script must contend for the same lock during migration.
    if LEGACY_LOCK.parent.is_dir():
        return LEGACY_LOCK
    return Path.home() / '.local' / 'state' / 'piper_titati' / '.piper_interface.lock'


def acquire_interface_lock():
    """Open the shared lock file and take the exclusive non-blocking lock."""
    path = interface_lock_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    lock = path.open('a')
    try:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock.close()
        raise
    return lock


def write_state_record(prefix, record):
    """Write one exclusive JSON evidence file under the user state directory."""
    directory = state_directory()
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / f'{prefix}-{time.time_ns()}.json'
    with path.open('x') as out:
        json.dump(record, out, indent=2)
    return path
