#!/usr/bin/env python3
"""tablet_bridge: the robot side of the tablet. ops/tablet/tablet_host.py (on the board's host) connects to 127.0.0.1:<port> and sends one JSON order per
line; this node turns them into what the stack already understands and answers with the tablet's view of the robot five times a second.

Orders: ir_a {x, y, yaw} = a NavigateToPose goal in the map frame; cancelar = cancel that goal; parar = STOP (/tablet/stop true, read by stop_gate, and every
Nav2 goal cancelled, as gn_supervisor cancels them); soltar_parada = /tablet/stop false; latido = the server is there. No latido for host_timeout_s (1.5 s)
while a goal is under way stops the chair: the server, the network or the tablet is gone and nobody could press STOP.
State line: {ubicacion, motivo} from /gn_supervisor/state (bridge_core.ubicacion), pose from /gn_loc/pose, viaje from the goal's feedback and result
(bridge_core.Viaje) with the route of /plan, bateria from /tracer_status, parada from stop_gate's /tablet/gate_state.
Also /tablet/alive (Empty, 5 Hz): stop_gate stops the chair if this node dies mid-motion. Started by socialtech_bringup's nav_live.launch.py with TABLET on."""
import json
import math
import queue
import socket
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, String

import bridge_core

try:
    from tracer_msgs.msg import TracerStatus
except ImportError:              # an image without the Tracer driver: no battery figure, everything else works
    TracerStatus = None

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Puerto:
    """The TCP side: one server connection at a time (a new one replaces the old), lines in through a queue, lines out from the ROS thread."""

    def __init__(self, port, log):
        self.q = queue.Queue()
        self.log = log
        self._conn = None
        self._lock = threading.Lock()
        self._srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._srv.bind(("127.0.0.1", port))
        self._srv.listen(2)
        threading.Thread(target=self._aceptar, daemon=True).start()

    def _aceptar(self):
        while True:
            conn, _ = self._srv.accept()
            with self._lock:
                if self._conn is not None:
                    self._conn.close()
                self._conn = conn
            threading.Thread(target=self._leer, args=(conn,), daemon=True).start()

    def _leer(self, conn):
        f = conn.makefile("rb")
        try:
            for line in f:
                try:
                    self.q.put(json.loads(line))
                except ValueError:
                    self.log.warn("unparsed line from tablet_host", throttle_duration_sec=10.0)
        except OSError:
            pass

    def enviar(self, msg):
        data = json.dumps(msg).encode() + b"\n"
        with self._lock:
            if self._conn is None:
                return
            try:
                self._conn.sendall(data)
            except OSError:
                self._conn.close()
                self._conn = None


class TabletBridge(Node):
    def __init__(self):
        super().__init__("tablet_bridge")
        P = self.declare_parameter
        self.host_timeout_s = P("host_timeout_s", 1.5).value
        self.puerto = Puerto(P("port", 8765).value, self.get_logger())
        self.now = time.monotonic
        self.viaje = bridge_core.Viaje()
        self.sup, self.pose, self.ruta, self.voltios = None, None, [], None
        self.parada_gate, self.parada_propia = None, False
        self.t_host = None
        self.goal = None              # the goal handle of the trip under way
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.cancel_all = self.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal")
        self.stop_pub = self.create_publisher(Bool, "/tablet/stop", LATCHED)
        self.alive_pub = self.create_publisher(Empty, "/tablet/alive", 10)
        self.create_subscription(String, "gn_supervisor/state", lambda m: setattr(self, "sup", m.data), LATCHED)
        self.create_subscription(PoseWithCovarianceStamped, "gn_loc/pose", self.on_pose, LATCHED)
        self.create_subscription(Path, "/plan", self.on_plan, 1)
        self.create_subscription(Bool, "/tablet/gate_state", lambda m: setattr(self, "parada_gate", m.data), LATCHED)
        if TracerStatus is not None:
            self.create_subscription(TracerStatus, "/tracer_status", lambda m: setattr(self, "voltios", round(m.battery_voltage, 2)), 10)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.05, self.tick, clock=steady)
        self.create_timer(0.2, self.enviar_estado, clock=steady)
        # No release at start-up: if a previous bridge died mid-trip, stop_gate is holding the chair and only the person at the tablet releases it (soltar_parada).
        # A goal left by that bridge is nobody's now: it is cancelled once the action's cancel service is up, so a release cannot set the chair off again.
        self._huerfanos_cancelados = False

    # ------------------------------------------------------------------ inputs
    def on_pose(self, m):
        p = m.pose.pose
        self.pose = {"x": p.position.x, "y": p.position.y, "yaw": yaw_of(p.orientation)}

    def on_plan(self, m):
        self.ruta = bridge_core.diezmar([(ps.pose.position.x, ps.pose.position.y) for ps in m.poses])

    # ------------------------------------------------------------------ orders
    def ir_a(self, o):
        if self.parada_propia:
            return
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(o["x"]), float(o["y"])
        qx, qy, qz, qw = bridge_core.yaw_a_quaternion(float(o["yaw"]))
        goal.pose.pose.orientation.x, goal.pose.pose.orientation.y, goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = qx, qy, qz, qw
        self._cancelar_goal()
        self.viaje.empezar(self.now())
        self.ruta = []
        fut = self.nav.send_goal_async(goal, feedback_callback=self.on_feedback)
        fut.add_done_callback(self.on_aceptado)

    def on_aceptado(self, fut):
        h = fut.result()
        if not h.accepted:
            self.viaje.terminar(self.now(), False)
            return
        self.goal = h
        h.get_result_async().add_done_callback(lambda f, h=h: self.on_resultado(h, f))

    def on_feedback(self, msg):
        fb = msg.feedback
        t = fb.estimated_time_remaining
        self.viaje.feedback(self.now(), fb.distance_remaining, t.sec + t.nanosec * 1e-9, fb.number_of_recoveries)

    def on_resultado(self, h, fut):
        if h is not self.goal:
            return
        self.goal = None
        st = fut.result().status
        if st == GoalStatus.STATUS_SUCCEEDED:
            self.viaje.terminar(self.now(), True)
        elif st == GoalStatus.STATUS_CANCELED:
            self.viaje.cancelar()      # by us, or by gn_supervisor holding Nav2: the server (tablet_core) keeps a trip cut from outside as paused
        else:
            self.viaje.terminar(self.now(), False)

    def _cancelar_goal(self):
        if self.goal is not None:
            self.goal.cancel_goal_async()
            self.goal = None

    def parar(self, por_que):
        self.parada_propia = True
        self.stop_pub.publish(Bool(data=True))
        self._cancelar_goal()
        if self.cancel_all.service_is_ready():
            self.cancel_all.call_async(CancelGoal.Request())     # empty id and stamp: every goal of the action
        self.viaje.cancelar()
        self.get_logger().warn(f"STOP ({por_que})")

    def orden(self, o):
        k = o.get("orden")
        if k == "latido":
            self.t_host = self.now()
        elif k == "ir_a":
            self.t_host = self.now()
            self.ir_a(o)
        elif k == "cancelar":
            self._cancelar_goal()
            self.viaje.cancelar()
        elif k == "parar":
            self.parar("tablet")
        elif k == "soltar_parada":
            self.parada_propia = False
            self.stop_pub.publish(Bool(data=False))

    # ------------------------------------------------------------------ every 50 ms / 200 ms
    def tick(self):
        if not self._huerfanos_cancelados and (self.viaje.activo or self.cancel_all.service_is_ready()):
            if not self.viaje.activo:                                # once ours exists there is nothing orphaned to cancel, and ours must live
                self.cancel_all.call_async(CancelGoal.Request())      # empty id and stamp: every goal of the action
            self._huerfanos_cancelados = True
        while True:
            try:
                self.orden(self.puerto.q.get_nowait())
            except queue.Empty:
                break
        if self.viaje.activo and not self.parada_propia and self.t_host is not None and self.now() - self.t_host > self.host_timeout_s:
            self.parar("no heartbeat from tablet_host")

    def enviar_estado(self):
        self.alive_pub.publish(Empty())
        ub, motivo = bridge_core.ubicacion(self.sup)
        v = self.viaje.estado()
        if v is not None:
            v = {**v, "ruta": self.ruta if self.viaje.activo else []}
        self.puerto.enviar({"ubicacion": ub, "motivo": motivo, "pose": self.pose if ub == "ok" else None, "viaje": v,
                            "bateria": None if self.voltios is None else {"voltios": self.voltios, "porcentaje": None},
                            "parada": bool(self.parada_gate if self.parada_gate is not None else self.parada_propia)})


def main():
    rclpy.init()
    node = TabletBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
