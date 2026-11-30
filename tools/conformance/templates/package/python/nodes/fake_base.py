#!/usr/bin/env python3
"""conformance double entry (driver @DRIVER@ double.program): @PYPKG@.double.fake_@DRIVER@."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from @PYPKG@.double.fake_@DRIVER@ import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
