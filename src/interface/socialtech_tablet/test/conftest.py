"""pytest src/interface/socialtech_tablet/test: the modules under test are in ../scripts (not a package: they are run by path). The node tests need the robot image
(rclpy, nav2_msgs, tracer_msgs) and are left out of the collection where it is missing; each is a plain script too (python3 test_x.py)."""
import importlib.util
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))

collect_ignore = []
if importlib.util.find_spec("rclpy") is None:
    collect_ignore += ["test_stop_gate_node.py", "test_tablet_bridge_node.py", "test_vista_mapeo_node.py"]
