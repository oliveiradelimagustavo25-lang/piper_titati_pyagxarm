from pathlib import Path

from piper_titati import runtime_paths


def test_legacy_lock_is_shared_when_legacy_directory_exists(tmp_path, monkeypatch):
    legacy = tmp_path / 'piper_test' / '.piper_interface.lock'
    monkeypatch.setattr(runtime_paths, 'LEGACY_LOCK', legacy)
    monkeypatch.setenv('HOME', str(tmp_path))
    assert runtime_paths.interface_lock_path() == (
        tmp_path / '.local/state/piper_titati/.piper_interface.lock'
    )
    legacy.parent.mkdir()
    assert runtime_paths.interface_lock_path() == legacy


def test_fault_evidence_uses_user_state_directory(tmp_path, monkeypatch):
    monkeypatch.setenv('HOME', str(tmp_path))
    monkeypatch.setenv('XDG_STATE_HOME', 'relative-state')
    assert runtime_paths.state_directory() == tmp_path / '.local/state/piper_titati'
    monkeypatch.setenv('XDG_STATE_HOME', str(tmp_path / 'state'))
    assert runtime_paths.state_directory() == Path(tmp_path, 'state', 'piper_titati')
