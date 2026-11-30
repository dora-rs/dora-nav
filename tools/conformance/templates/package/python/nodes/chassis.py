#!/usr/bin/env python3
"""dora node entry (driver @DRIVER@ node.path): the chassis adapter, @PYPKG@.chassis_node."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from @PYPKG@.chassis_node import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
