from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from conftest import sdk

gs_usb = sdk.transport.gs_usb


def test_writer_contention_times_out_without_sending():
    backend = gs_usb.GsUsbBackend(io_timeout=0.01)
    backend._dev = Mock()
    backend._tx_lock = Mock()
    backend._tx_lock.acquire.return_value = False
    with pytest.raises(TimeoutError, match="another USB write"):
        backend.send(1, b"")
    backend._tx_lock.acquire.assert_called_once_with(timeout=backend.io_timeout)
    backend._tx_lock.release.assert_not_called()
    backend._dev.write.assert_not_called()
    assert not backend._pending


def test_late_echo_cannot_release_an_expired_write(monkeypatch):
    backend = gs_usb.GsUsbBackend(io_timeout=0.1)
    backend._dev = Mock()
    backend._dev.write.return_value = gs_usb._FRAME.size
    backend._pending.update(range(gs_usb.MAX_IN_FLIGHT))
    backend._next_echo = gs_usb.MAX_IN_FLIGHT
    clock = [1.0]

    def late_echo(timeout):
        clock[0] += timeout + 0.01
        backend._pending.remove(0)

    monkeypatch.setattr(gs_usb, "time", SimpleNamespace(monotonic=lambda: clock[0]))
    monkeypatch.setattr(backend._in_flight, "wait", late_echo)
    with pytest.raises(TimeoutError, match="deadline expired"):
        backend.send(1, b"")
    backend._dev.write.assert_not_called()
    assert backend._pending == set(range(1, gs_usb.MAX_IN_FLIGHT))
    backend.send(2, b"")
    backend._dev.write.assert_called_once()
    assert len(backend._pending) == gs_usb.MAX_IN_FLIGHT


def test_failed_write_after_wrap_preserves_an_older_pending_echo():
    backend = gs_usb.GsUsbBackend()
    backend._dev = Mock()
    backend._dev.write.side_effect = OSError("disconnected")
    backend._pending.add(0)
    backend._next_echo = 0
    with pytest.raises(TimeoutError, match="USB write failed"):
        backend.send(1, b"")
    assert backend._pending == {0}
    assert not backend._tx_lock.locked()
