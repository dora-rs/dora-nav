"""python -m @PYPKG@ <config.json>: the chassis adapter node."""
import sys

from .chassis_node import main

sys.exit(main())
