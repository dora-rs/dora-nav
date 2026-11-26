"""conflib.stop_signals (pre-phase-2 P5 a): the stop signals are ignored during a suite's cleanup."""
import os
import signal
import time

import pytest

from conflib import stop_signals

STOP = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)


@pytest.fixture
def raising():
    """A stop handler as run.py's: raises KeyboardInterrupt. Restored afterwards."""
    hits = []

    def handler(signum, frame):
        hits.append(signum)
        raise KeyboardInterrupt
    before = [(s, signal.getsignal(s)) for s in STOP]
    for s in STOP:
        signal.signal(s, handler)
    try:
        yield {"handler": handler, "hits": hits}
    finally:
        for s, h in before:
            signal.signal(s, h)


def test_the_stop_signals():
    assert stop_signals.STOP_SIGNALS == STOP


def test_ignored_inside_restored_after(raising):
    with stop_signals.ignored():
        assert [signal.getsignal(s) for s in STOP] == [signal.SIG_IGN] * 3
        for s in STOP:
            os.kill(os.getpid(), s)
        for _ in range(20):
            time.sleep(0.005)
    assert raising["hits"] == [] and [signal.getsignal(s) for s in STOP] == [raising["handler"]] * 3


def test_restored_when_the_cleanup_raises(raising):
    with pytest.raises(RuntimeError):
        with stop_signals.ignored():
            raise RuntimeError("dora stop failed")
    assert [signal.getsignal(s) for s in STOP] == [raising["handler"]] * 3


def test_an_inherited_sig_ign_stays(raising):
    signal.signal(signal.SIGHUP, signal.SIG_IGN)                  # nohup
    with stop_signals.ignored():
        pass
    assert signal.getsignal(signal.SIGHUP) == signal.SIG_IGN
    assert signal.getsignal(signal.SIGTERM) is raising["handler"]


def test_nested(raising):
    with stop_signals.ignored():
        with stop_signals.ignored():
            pass
        assert [signal.getsignal(s) for s in STOP] == [signal.SIG_IGN] * 3
    assert [signal.getsignal(s) for s in STOP] == [raising["handler"]] * 3


def test_a_stop_handler_firing_during_the_switch_is_swallowed(raising, monkeypatch):
    """A KeyboardInterrupt from a stop handler that fires while the handlers are being switched never leaves the
    cleanup's start: the switch is done again and the handlers from before come back afterwards."""
    real, calls = stop_signals._set, []

    def flaky(sig, h):
        calls.append(sig)
        if len(calls) == 2:
            raise KeyboardInterrupt
        real(sig, h)
    monkeypatch.setattr(stop_signals, "_set", flaky)
    try:
        with stop_signals.ignored():
            assert [signal.getsignal(s) for s in STOP] == [signal.SIG_IGN] * 3
    except KeyboardInterrupt:
        pytest.fail("a KeyboardInterrupt during the switch escaped")
    monkeypatch.setattr(stop_signals, "_set", real)
    assert [signal.getsignal(s) for s in STOP] == [raising["handler"]] * 3


def test_off_the_main_thread_nothing_changes(raising):
    import threading
    out = []

    def worker():
        try:
            with stop_signals.ignored():
                out.append([signal.getsignal(s) for s in STOP])
        except Exception as e:   # noqa: BLE001
            out.append(e)
    t = threading.Thread(target=worker)
    t.start()
    t.join()
    assert out == [[raising["handler"]] * 3]
