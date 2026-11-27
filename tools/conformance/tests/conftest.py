import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
CONF = os.path.dirname(HERE)
sys.path.insert(0, CONF)
sys.path.insert(0, os.path.join(os.path.dirname(CONF), "profile"))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(CONF)), "modules", "chassis",
                                "tracer_dora_node", "double"))
sys.path.insert(0, os.path.join(CONF, "selftest"))     # the Ackermann reference kit's codec, base and driver
