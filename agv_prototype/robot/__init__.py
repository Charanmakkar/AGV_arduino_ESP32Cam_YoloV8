"""Hardware + control layer for the three-wheel (2 driven wheels + caster) AGV prototype."""
import os
import sys

# The perception modules (lane / obstacle / fusion) live in the ROS2 package folder so that the
# plain-Python runner and the ROS2 nodes share ONE copy of the code.
_PERCEPTION = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "ros2_ws", "src", "agv_vision"))
if os.path.isdir(_PERCEPTION) and _PERCEPTION not in sys.path:
    sys.path.append(_PERCEPTION)
