#!/usr/bin/env python3
"""stop_gate: the last link before the base. The collision monitor publishes on cmd_vel_monitor (nav2_robot_overrides.yaml) and this node republishes
on cmd_vel, the topic the Tracer base and the simulator's base model read, unless the tablet's STOP is on (logic and reasons in gate_core.py).
In:  cmd_vel_monitor (Twist), /tablet/stop (Bool, transient local: true = stop, false = release; from tablet_bridge), /tablet/alive (Empty, tablet_bridge's heartbeat).
Out: cmd_vel (Twist; while stopped a zero every 50 ms, so the base's own command timeout never decides), /tablet/gate_state (Bool, transient local).
Parameters: in_topic, out_topic, alive_timeout_s (1.0), require_alive (True; nav_robot.launch.py sets it from TABLET, so without the tablet the gate is a
pass-through that only obeys an explicit stop). Started by socialtech_bringup's nav_robot.launch.py whenever Nav2 is."""
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty

import gate_core

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class StopGate(Node):
    def __init__(self):
        super().__init__("stop_gate")
        P = self.declare_parameter
        self.gate = gate_core.Gate(P("alive_timeout_s", 1.0).value, P("require_alive", True).value)
        self.now = time.monotonic
        self.out = self.create_publisher(Twist, P("out_topic", "cmd_vel").value, 10)
        self.state_pub = self.create_publisher(Bool, "/tablet/gate_state", LATCHED)
        self.create_subscription(Twist, P("in_topic", "cmd_vel_monitor").value, self.on_cmd, 10)
        self.create_subscription(Bool, "/tablet/stop", self.on_stop, LATCHED)
        self.create_subscription(Empty, "/tablet/alive", lambda m: self.gate.on_alive(self.now()), 10)
        self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))   # wall time, whatever /clock does
        self._published = None
        self.publish_state()

    def publish_state(self):
        if self._published != self.gate.parada:
            self._published = self.gate.parada
            self.state_pub.publish(Bool(data=self.gate.parada))
            if self.gate.parada:                 # two calls on two lines: rclpy ties a severity to the calling line and raises if it changes
                self.get_logger().warn(f"stopped ({self.gate.motivo})")
            else:
                self.get_logger().info("released: velocities pass")

    def on_cmd(self, m):
        self.gate.on_cmd(self.now(), (m.linear.x, m.angular.z))
        if self.gate.parada:
            self.out.publish(Twist())
        else:
            self.out.publish(m)          # the whole message as the monitor sent it
        self.publish_state()

    def on_stop(self, m):
        self.gate.on_stop(self.now(), m.data)
        self.publish_state()

    def tick(self):
        if self.gate.tick(self.now()):
            self.out.publish(Twist())
        self.publish_state()


def main():
    rclpy.init()
    node = StopGate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
