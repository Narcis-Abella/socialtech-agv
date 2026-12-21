"""The real tablet_bridge node against a fake Nav2: an `ir_a` order over its TCP port becomes a NavigateToPose goal at that pose, its state lines carry the
protocol's keys, and a `parar` publishes the STOP on /tablet/stop. Run where the package is built (the robot image): python3 test_tablet_bridge_node.py."""
import json
import math
import os
import socket
import subprocess
import sys
import time

os.environ["ROS_DOMAIN_ID"] = "93"   # fake Nav2: never on the domain of a running robot
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
try:
    import rclpy
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionServer, CancelResponse
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool
except ImportError:
    print("skip: needs rclpy and nav2_msgs (run it in the robot image)")
    sys.exit(0)

HERE = os.path.dirname(os.path.abspath(__file__))
NODE = os.path.join(HERE, "..", "scripts", "tablet_bridge.py")
PORT = 18765
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
KEYS = {"ubicacion", "motivo", "pose", "viaje", "bateria", "parada"}


def test_tablet_bridge_node():
    rclpy.init()
    node = rclpy.create_node("fake_nav2")
    goals, stops = [], []

    def execute(handle):
        goals.append(handle.request.pose)
        while handle.is_active and not handle.is_cancel_requested:
            time.sleep(0.05)
        if handle.is_cancel_requested:
            handle.canceled()
        return NavigateToPose.Result()

    ActionServer(node, NavigateToPose, "navigate_to_pose", execute_callback=execute, cancel_callback=lambda h: CancelResponse.ACCEPT)
    node.create_subscription(Bool, "/tablet/stop", lambda m: stops.append(m.data), LATCHED)
    proc = subprocess.Popen([sys.executable, NODE, "--ros-args", "-p", f"port:={PORT}"])
    try:
        sock = None
        end = time.monotonic() + 10
        while sock is None and time.monotonic() < end:
            try:
                sock = socket.create_connection(("127.0.0.1", PORT), timeout=1)
            except OSError:
                rclpy.spin_once(node, timeout_sec=0.2)
        assert sock, "tablet_bridge did not open its port"
        f = sock.makefile("rwb")

        def send(m):
            f.write(json.dumps(m).encode() + b"\n"); f.flush()

        state = json.loads(f.readline())
        assert set(state) == KEYS, state
        # a (re)started bridge must not release a STOP by itself: stop_gate may be holding a chair whose previous bridge died mid-trip
        assert False not in stops, "tablet_bridge published a release at start-up"
        executor = rclpy.executors.MultiThreadedExecutor()
        executor.add_node(node)
        end = time.monotonic() + 8
        sent = False
        while not goals and time.monotonic() < end:
            send({"orden": "latido"})
            if not sent:
                send({"orden": "ir_a", "x": 3.5, "y": -1.25, "yaw": math.pi / 2}); sent = True
            executor.spin_once(timeout_sec=0.1)
        assert goals, "no NavigateToPose goal arrived"
        p = goals[0]
        assert p.header.frame_id == "map" and (p.pose.position.x, p.pose.position.y) == (3.5, -1.25)
        assert abs(p.pose.orientation.z - math.sin(math.pi / 4)) < 1e-6
        send({"orden": "parar"})
        end = time.monotonic() + 3
        while True not in stops and time.monotonic() < end:
            send({"orden": "latido"}); executor.spin_once(timeout_sec=0.1)
        assert True in stops, "parar did not publish /tablet/stop"
        sock.close()
    finally:
        proc.terminate(); proc.wait(5)
        node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    test_tablet_bridge_node()
    print("ok")
