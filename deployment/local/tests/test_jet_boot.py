from unittest.mock import Mock
import pytest
from deployment.local import jet_boot as boot


@pytest.fixture
def calls(monkeypatch):
    calls = []
    monkeypatch.setattr(boot.sp, 'run', lambda args, **kw: calls.append(args))
    monkeypatch.setattr(boot, 'launch', lambda *args: calls.append(args))
    monkeypatch.setattr(boot, 'holders', lambda dev: ['42'])
    monkeypatch.setattr(boot, 'owner', lambda: ['42'])
    return calls


def test_switch_after_release(monkeypatch, calls):
    monkeypatch.setattr(boot, 'mode', Mock(side_effect=['factory', 'free']))
    boot.driver(True)
    assert calls[0][-2:] == ['stop', boot.FACTORY]
    assert calls[1][1] == ['ros2','run','ros_robot_controller','ros_robot_controller']
    assert calls[1][2]['IDC_VENDOR_FEEDBACK_HZ'] == '10'
    assert len(calls) == 2


def test_no_duplicate(monkeypatch, calls):
    monkeypatch.setattr(boot, 'mode', Mock(side_effect=['factory', 'enhanced']))
    with pytest.raises(ValueError):
        boot.driver(True)
    assert len(calls) == 1


@pytest.mark.parametrize('start', [True, False])
def test_reuse(monkeypatch, calls, start):
    monkeypatch.setattr(boot, 'mode', lambda: 'enhanced')
    boot.driver(start)
    assert not calls


@pytest.mark.parametrize('mode', ['factory', 'free'])
def test_status_never_starts(monkeypatch, calls, mode):
    monkeypatch.setattr(boot, 'mode', lambda: mode)
    with pytest.raises(ValueError):
        boot.driver(False)
    assert not calls


def test_multiple_owners(monkeypatch, calls):
    monkeypatch.setattr(boot, 'factory_state', lambda: 'inactive')
    monkeypatch.setattr(boot, 'holders', lambda device: ['1','2'])
    with pytest.raises(ValueError):
        boot.driver(True)
    assert not calls


def test_wait_for_delayed_open(monkeypatch, calls):
    monkeypatch.setattr(boot, 'mode', Mock(side_effect=['factory','free']))
    monkeypatch.setattr(boot.time, 'sleep', lambda _: None)
    delayed = Mock(side_effect=[[], [], ['42']])
    monkeypatch.setattr(boot, 'holders', delayed)
    boot.driver(True)
    assert delayed.call_count == 3
    assert len(calls) == 2
