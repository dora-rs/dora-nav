#!/usr/bin/env python3
"""tracer_ctl -- the old name of tools/nav_ctl.py (plan 4 wrap-up): same commands, same output, same exit codes.

Kept so scripts and habits on the robots (the Orin's Tracer) keep working; new uses call tools/nav_ctl.py.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from nav_ctl import main, send_command, socket  # noqa: E402,F401  (re-exported for old importers)

if __name__ == "__main__":
    print("note: tools/tracer_ctl.py is now tools/nav_ctl.py (same commands); this name forwards to it", file=sys.stderr)
    main()
