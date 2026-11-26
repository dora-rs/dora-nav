"""The stop signals (Ctrl-C, SIGTERM, SIGHUP) during a suite's cleanup (pre-phase-2 P5).

run.py makes each stop signal raise KeyboardInterrupt during check and selftest, so a suite's finally blocks run
(dora stop, the double's end). One arriving while such a finally is already running would cut it short, so each
suite runs its finally inside ignored(): SIG_IGN for the three, the previous handlers back afterwards. A signal that
arrives meanwhile is dropped by the kernel: the cleanup runs to its end and the run goes on. Only the few bytecodes
between the start of the finally and the switch are not covered."""
import signal

STOP_SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)


def _set(sig, h):
    try:
        signal.signal(sig, h)
    except ValueError:                 # not the main thread: nothing to switch
        pass


class ignored:
    """with ignored(): <cleanup> -- the stop signals are SIG_IGN inside and as they were before afterwards, also when
    the cleanup raises. A handler not set from Python (getsignal() None) is left alone. A stop handler that fires
    while the handlers are being switched (its KeyboardInterrupt) is swallowed and the switch done again: the cleanup
    has begun, and a signal during it is ignored."""

    def __enter__(self):
        before = None
        while True:
            try:
                if before is None:
                    before = [(sig, signal.getsignal(sig)) for sig in STOP_SIGNALS]
                for sig, h in before:
                    if h is not None:
                        _set(sig, signal.SIG_IGN)
                break
            except KeyboardInterrupt:
                continue
        self._saved = [(sig, h) for sig, h in before if h is not None]
        return self

    def __exit__(self, *exc):
        for sig, h in self._saved:
            _set(sig, h)
        return False
