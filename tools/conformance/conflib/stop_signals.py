"""The stop signals (Ctrl-C, SIGTERM, SIGHUP) during a suite's cleanup (pre-phase-2 P5).

run.py makes each stop signal raise KeyboardInterrupt during check and selftest, so a suite's finally blocks run
(dora stop, the double's end). One arriving while such a finally is already running would cut it short, so each
suite runs its finally inside deferred(): a handler that only records the signal for the three, the previous handlers
back afterwards. A signal recorded meanwhile is delivered once the cleanup is over: the previous handler is called
with it (run.py's raises KeyboardInterrupt), so the cleanup runs to its end and then the run stops. Only the few
bytecodes between the start of the finally and the switch are not covered."""
import signal
import threading

STOP_SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)


def _set(sig, h):
    try:
        signal.signal(sig, h)
    except ValueError:                 # not the main thread: nothing to switch
        pass


class deferred:
    """with deferred(): <cleanup> -- the stop signals are recorded inside, not acted on; afterwards the previous
    handlers are back, also when the cleanup raises, and the first recorded signal is handed to its previous handler
    (a Python callable; KeyboardInterrupt for SIG_DFL) unless an exception is already in flight. A handler not set
    from Python (getsignal() None) and an inherited SIG_IGN are left alone. A stop handler that fires while the
    handlers are being switched (its KeyboardInterrupt) counts as a recorded signal: it is swallowed, the switch done
    again, and the KeyboardInterrupt raised at the end. Off the main thread nothing changes."""

    def __init__(self):
        self._got = []
        self._saved = []

    def _record(self, signum, frame):
        self._got.append(signum)

    def __enter__(self):
        if threading.current_thread() is not threading.main_thread():
            return self
        before = None
        while True:
            try:
                if before is None:
                    before = [(sig, signal.getsignal(sig)) for sig in STOP_SIGNALS]
                self._saved = [(sig, h) for sig, h in before if h is not None and h != signal.SIG_IGN]
                for sig, _ in self._saved:
                    _set(sig, self._record)
                break
            except KeyboardInterrupt:
                # a stop handler fired before the switch: defer it. Its handler may have changed the handlers
                # meanwhile (run.py's sets SIG_IGN); a fresh read then keeps them as they are now.
                self._got.append(None)
                if before is not None and not self._saved_untouched(before):
                    before = None
        return self

    def _saved_untouched(self, before):
        """True if every handler still is what before read, or already the recorder (switched before the
        interrupt)."""
        for sig, h in before:
            now = signal.getsignal(sig)
            if now != h and now != self._record:
                return False
        return True

    def __exit__(self, exc_type, exc, tb):
        pending = list(self._saved)
        while pending:
            sig, h = pending[0]
            try:
                _set(sig, h)
                pending.pop(0)
            except KeyboardInterrupt:  # a handler already restored fired: the cleanup is over, but finish restoring
                self._got.append(None)
        if not self._got or exc_type is not None:
            return False
        first = self._got[0]
        if first is not None:
            h = dict(self._saved).get(first)
            if callable(h):
                h(first, None)         # run.py's stop handler: ignores later ones, raises KeyboardInterrupt
                return False
        raise KeyboardInterrupt
