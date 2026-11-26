"""conflib.stop_signals (pre-phase-2 P5 a): the stop signals are deferred during a suite's cleanup."""
import os
import signal
import time

import pytest

from conflib import stop_signals

STOP = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)


@pytest.fixture
def raising():
    """A stop handler as run.py's: the first one counts (SIG_IGN for the three), raises KeyboardInterrupt. Restored
    afterwards."""
    hits = []

    def handler(signum, frame):
        hits.append(signum)
        for s in STOP:
            signal.signal(s, signal.SIG_IGN)
        raise KeyboardInterrupt
    before = [(s, signal.getsignal(s)) for s in STOP]
    for s in STOP:
        signal.signal(s, handler)
    try:
        yield {"handler": handler, "hits": hits}
    finally:
        for s, h in before:
            signal.signal(s, h)


def _settle():
    for _ in range(20):
        time.sleep(0.005)


def test_the_stop_signals():
    assert stop_signals.STOP_SIGNALS == STOP


def test_without_a_signal_nothing_happens(raising):
    with stop_signals.deferred() as d:
        assert all(signal.getsignal(s) == d._record for s in STOP)
    assert raising["hits"] == [] and [signal.getsignal(s) for s in STOP] == [raising["handler"]] * 3


def test_a_signal_during_the_cleanup_is_delivered_after_it(raising):
    done = []
    with pytest.raises(KeyboardInterrupt):
        with stop_signals.deferred():
            os.kill(os.getpid(), signal.SIGTERM)
            _settle()
            done.append("cleanup ran to its end")
    assert done == ["cleanup ran to its end"]
    assert raising["hits"] == [signal.SIGTERM]                    # handed to the previous handler, once
    assert [signal.getsignal(s) for s in STOP] == [signal.SIG_IGN] * 3   # which ignores the later ones


def test_several_signals_count_once(raising):
    with pytest.raises(KeyboardInterrupt):
        with stop_signals.deferred():
            for s in STOP:
                os.kill(os.getpid(), s)
            _settle()
    assert raising["hits"] == [signal.SIGINT]


def test_restored_when_the_cleanup_raises(raising):
    with pytest.raises(RuntimeError):
        with stop_signals.deferred():
            raise RuntimeError("dora stop failed")
    assert [signal.getsignal(s) for s in STOP] == [raising["handler"]] * 3


def test_an_exception_in_flight_wins(raising):
    with pytest.raises(RuntimeError):
        with stop_signals.deferred():
            os.kill(os.getpid(), signal.SIGINT)
            _settle()
            raise RuntimeError("dora stop failed")
    assert raising["hits"] == [] and [signal.getsignal(s) for s in STOP] == [raising["handler"]] * 3


def test_sig_dfl_becomes_keyboard_interrupt():
    before = signal.getsignal(signal.SIGHUP)
    signal.signal(signal.SIGHUP, signal.SIG_DFL)
    try:
        with pytest.raises(KeyboardInterrupt):
            with stop_signals.deferred():
                os.kill(os.getpid(), signal.SIGHUP)
                _settle()
        assert signal.getsignal(signal.SIGHUP) == signal.SIG_DFL
    finally:
        signal.signal(signal.SIGHUP, before)


def test_an_inherited_sig_ign_stays(raising):
    signal.signal(signal.SIGHUP, signal.SIG_IGN)                  # nohup
    with stop_signals.deferred():
        assert signal.getsignal(signal.SIGHUP) == signal.SIG_IGN
        os.kill(os.getpid(), signal.SIGHUP)
        _settle()
    assert signal.getsignal(signal.SIGHUP) == signal.SIG_IGN
    assert signal.getsignal(signal.SIGTERM) is raising["handler"] and raising["hits"] == []


def test_nested_hands_the_signal_to_the_outer_one(raising):
    after_inner = []
    with pytest.raises(KeyboardInterrupt):
        with stop_signals.deferred():
            with stop_signals.deferred():
                os.kill(os.getpid(), signal.SIGTERM)
                _settle()
            after_inner.append("outer cleanup goes on")
    assert after_inner == ["outer cleanup goes on"] and raising["hits"] == [signal.SIGTERM]


def test_a_stop_handler_firing_during_the_switch_is_deferred(raising, monkeypatch):
    """A KeyboardInterrupt from a stop handler that fires while the handlers are being switched never leaves the
    cleanup's start; the cleanup runs, and the KeyboardInterrupt comes at its end."""
    real, calls = stop_signals._set, []

    def flaky(sig, h):
        calls.append(sig)
        if len(calls) == 2:
            raise KeyboardInterrupt
        real(sig, h)
    monkeypatch.setattr(stop_signals, "_set", flaky)
    done = []
    with pytest.raises(KeyboardInterrupt):
        with stop_signals.deferred() as d:
            assert all(signal.getsignal(s) == d._record for s in STOP)
            done.append("cleanup")
    monkeypatch.setattr(stop_signals, "_set", real)
    assert done == ["cleanup"]
    assert [signal.getsignal(s) for s in STOP] == [raising["handler"]] * 3


def test_a_signal_while_the_handlers_are_read_is_deferred(raising, monkeypatch):
    """The reviewer's window: run.py's handler fires while __enter__ reads the handlers. It sets SIG_IGN and raises;
    the KeyboardInterrupt is not lost (it comes at the end), so the run can still be stopped."""
    real, n = signal.getsignal, []

    def getsignal(sig):
        n.append(sig)
        if len(n) == 2:
            raising["handler"](sig, None)
        return real(sig)
    monkeypatch.setattr(stop_signals.signal, "getsignal", getsignal)
    done = []
    with pytest.raises(KeyboardInterrupt):
        with stop_signals.deferred():
            done.append("cleanup")
    monkeypatch.setattr(stop_signals.signal, "getsignal", real)
    assert done == ["cleanup"] and [signal.getsignal(s) for s in STOP] == [signal.SIG_IGN] * 3


def test_off_the_main_thread_nothing_changes(raising):
    import threading
    out = []

    def worker():
        try:
            with stop_signals.deferred():
                out.append([signal.getsignal(s) for s in STOP])
        except BaseException as e:   # noqa: BLE001
            out.append(e)
    t = threading.Thread(target=worker)
    t.start()
    t.join()
    assert out == [[raising["handler"]] * 3]
