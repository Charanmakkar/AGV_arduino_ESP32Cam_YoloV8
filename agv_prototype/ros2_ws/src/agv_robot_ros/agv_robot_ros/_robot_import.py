"""Make the plain-Python `robot` package (hardware drivers) importable from ROS2 nodes.

Set AGV_PROTOTYPE_DIR to the folder that contains robot/ and config/ (default: ~/agv_prototype).
"""
import os
import sys


def import_robot():
    try:
        import robot  # noqa: F401
    except ImportError:
        root = os.environ.get("AGV_PROTOTYPE_DIR", os.path.expanduser("~/agv_prototype"))
        if not os.path.isdir(os.path.join(root, "robot")):
            raise ImportError(
                f"Cannot find the 'robot' package. Set AGV_PROTOTYPE_DIR to your agv_prototype folder "
                f"(looked in {root}).")
        sys.path.insert(0, root)
        import robot  # noqa: F401
    return robot
