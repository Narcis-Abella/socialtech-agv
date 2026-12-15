"""The real stop_gate node: velocities pass from cmd_vel_monitor to cmd_vel, and after a STOP on /tablet/stop only zeros reach cmd_vel until it is released;
the same when the bridge's heartbeat goes silent mid-motion.
Run where the package is built (the robot image): python3 test_stop_gate_node.py (own DDS domain, localhost only)."""
import os
import subprocess
import sys
import time

os.environ["ROS_DOMAIN_ID"] = "92"   # fake velocities: never on the domain of a running robot
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
try:
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool, Empty
except ImportError:
    print("skip: needs rclpy (run it in the robot image)")
    sys.exit(0)

HERE = os.path.dirname(os.path.abspath(__file__))
NODE = os.path.join(HERE, "..", "scripts", "stop_gate.py")
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def test_stop_gate_node():
    rclpy.init()
    node = rclpy.create_node("test_stop_gate")
    out = []
    node.create_subscription(Twist, "cmd_vel", lambda m: out.append((time.monotonic(), m.linear.x, m.angular.z)), 50)
    cmd = node.create_publisher(Twist, "cmd_vel_monitor", 10)
    alive = node.create_publisher(Empty, "/tablet/alive", 10)
    stop = node.create_publisher(Bool, "/tablet/stop", LATCHED)
    proc = subprocess.Popen([sys.executable, NODE])
    try:
        def drive(seconds, v=0.3, heartbeat=True):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                if heartbeat:
                    alive.publish(Empty())
                t = Twist(); t.linear.x, t.angular.z = v, v / 3
                cmd.publish(t)
                rclpy.spin_once(node, timeout_sec=0.05)
        drive(3.0, v=0.0)                                     # discovery with the chair still: a velocity before the first heartbeat is a "sin_bridge" stop, by design
        drive(1.0)                                            # velocities flow
        assert any(abs(x - 0.3) < 1e-9 for _, x, _ in out), "no velocity passed through the gate"
        stop.publish(Bool(data=True))
        drive(0.5)
        t_stop = time.monotonic()
        drive(1.5)
        after = [(x, z) for t, x, z in out if t > t_stop]
        assert after and all(x == 0.0 and z == 0.0 for x, z in after), f"non-zero after STOP: {after[:5]}"
        stop.publish(Bool(data=False))
        drive(0.5)
        t_go = time.monotonic()
        drive(1.0)
        assert any(abs(x - 0.3) < 1e-9 for t, x, _ in out if t > t_go), "still stopped after the release"
        drive(1.5, heartbeat=False)                           # the bridge dies mid-motion: alive_timeout_s is 1.0
        t_mute = time.monotonic()
        drive(0.5, heartbeat=False)
        after = [(x, z) for t, x, z in out if t > t_mute]
        assert after and all(x == 0.0 and z == 0.0 for x, z in after), f"still moving without a heartbeat: {after[:5]}"
        t_back = time.monotonic()
        drive(1.0)
        assert all(x == 0.0 for t, x, _ in out if t > t_back), "a heartbeat that comes back must not release the stop by itself"
    finally:
        proc.terminate(); proc.wait(5)
        node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    test_stop_gate_node()
    print("ok")
