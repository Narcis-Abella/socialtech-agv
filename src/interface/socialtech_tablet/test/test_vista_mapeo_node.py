"""The real vista_mapeo node: nothing goes out until the still phase's IMU has levelled the view, then each /cloud_registered becomes one "vista" line on its
TCP port with the scan's wall and floor cells and the levelled pose. Run where the package is built (the robot image): python3 test_vista_mapeo_node.py."""
import json
import os
import socket
import subprocess
import sys
import time

os.environ["ROS_DOMAIN_ID"] = "94"   # never on the domain of a running robot
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
try:
    import rclpy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header
except ImportError:
    print("skip: needs rclpy (run it in the robot image)")
    sys.exit(0)

HERE = os.path.dirname(os.path.abspath(__file__))
NODE = os.path.join(HERE, "..", "scripts", "vista_mapeo.py")
PORT = 18766
ALTURA = 0.53


def nube(node, puntos):
    return point_cloud2.create_cloud_xyz32(Header(frame_id="camera_init", stamp=node.get_clock().now().to_msg()), puntos)


def main():
    rclpy.init()
    node = rclpy.create_node("fake_fastlio")
    imu, odom, cloud = (node.create_publisher(t, n, 10) for t, n in ((Imu, "/livox/imu"), (Odometry, "/Odometry"), (PointCloud2, "/cloud_registered")))
    proc = subprocess.Popen([sys.executable, NODE, "--ros-args", "-p", f"puerto:={PORT}", "-p", "imu_s:=1.0", "-p", f"altura_sensor:={ALTURA}"])
    try:
        sock, end = None, time.monotonic() + 10
        while sock is None and time.monotonic() < end:
            try:
                sock = socket.create_connection(("127.0.0.1", PORT), timeout=1)
            except OSError:
                time.sleep(0.2)
        assert sock, "vista_mapeo did not open its port"
        sock.settimeout(0.1)
        recibido = b""

        def leer(segundos):
            nonlocal recibido
            end = time.monotonic() + segundos
            while b"\n" not in recibido and time.monotonic() < end:
                try:
                    recibido += sock.recv(65536)
                except (socket.timeout, TimeoutError):
                    pass
                yield

        pared = [(2.0, 0.0, 1.0 - ALTURA)]                       # 2 m ahead, 1 m above the floor: a wall cell [200, 0]
        # test_sin_nivel_no_envia: scans before the IMU has levelled the view send nothing
        for _ in leer(1.5):
            cloud.publish(nube(node, pared))
            time.sleep(0.1)
        assert recibido == b"", f"vista_mapeo sent before levelling: {recibido[:200]}"
        # test_envia_celdas: 1 s of IMU at rest (g units, as the Mid-360), a pose, then a scan -> one "vista" line
        t_end = time.monotonic() + 1.5
        while time.monotonic() < t_end:
            m = Imu()
            m.linear_acceleration.z = 1.0
            imu.publish(m)
            time.sleep(0.01)
        o = Odometry()
        o.pose.pose.orientation.w = 1.0
        for _ in leer(5.0):
            odom.publish(o)
            cloud.publish(nube(node, pared + [(1.0, 1.0, 0.02 - ALTURA)]))
            time.sleep(0.1)
        msg = json.loads(recibido.split(b"\n")[0])
        assert msg["tipo"] == "vista", msg
        assert [200, 0] in msg["pared"], msg
        assert [100, 100] in msg["suelo"], msg
        assert msg["pose"] is None or abs(msg["pose"]["x"]) < 1e-6, msg
        later = [json.loads(x) for x in recibido.split(b"\n")[1:] if x.strip()]
        assert all(x["tipo"] == "vista" for x in later)
        print("ok: test_sin_nivel_no_envia, test_envia_celdas")
    finally:
        proc.terminate()
        proc.wait(timeout=10)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
