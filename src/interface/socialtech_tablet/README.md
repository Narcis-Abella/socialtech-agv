# socialtech_tablet

The robot side of the tablet (the iPad on the chair). `ops/tablet/tablet_host.py` runs on the board's host, serves the tablet's page and talks to the
two nodes of this package, which run in the robot image.

| Node | What |
|---|---|
| `scripts/tablet_bridge.py` | TCP on 127.0.0.1:8765 (`port`), one JSON object per line: orders in (`ir_a`, `cancelar`, `parar`, `soltar_parada`, `latido`), the tablet's view of the robot out five times a second. Goals go to Nav2's `navigate_to_pose`; the localization words come from `/gn_supervisor/state`, the pose from `/gn_loc/pose`, the route from `/plan`, the battery from `/tracer_status`. No heartbeat for 1.5 s during a trip = STOP. Started by `nav_live.launch.py` with `TABLET` on (default; `ops/nav_live.sh` passes it) |
| `scripts/stop_gate.py` | Between the collision monitor (`cmd_vel_monitor`, `nav2_robot_overrides.yaml`) and the base (`cmd_vel`): passes the velocities, or a zero every 50 ms while `/tablet/stop` is true or `tablet_bridge` went silent mid-motion. Started by `nav_robot.launch.py` whenever Nav2 is; with `TABLET=0` it only obeys an explicit stop |
| `scripts/vista_mapeo.py` | The tablet's live view while recording, started by `ops/record_bag.sh` with `VISTA=1` (`nice -n 10`, background) next to FAST-LIO2: each `/cloud_registered` becomes one line `{"tipo": "vista", t, pose, pared, suelo}` on the same TCP port as `tablet_bridge` (`puerto`, 8765; the two never run together). Nothing goes out until `imu_s` (2 s) of `/livox/imu` have levelled the view: FAST-LIO2's world is the IMU's at start. `altura_sensor` (0.53 m) is the IMU's height above the floor. Best effort on every topic |
| `scripts/bridge_core.py`, `scripts/gate_core.py`, `scripts/vista_core.py` | Their logic without ROS |

The tablet's STOP does not replace the chair's emergency button: Wi-Fi can drop, and the button cuts the power whatever happens. It does not stop someone
driving with the remote control either: the remote does not go through ROS.

## Tests

`pytest src/interface/socialtech_tablet/test` (no ROS: the cores). In the robot image, each node test as a script: `python3 test/test_stop_gate_node.py`,
`python3 test/test_tablet_bridge_node.py`, `python3 test/test_vista_mapeo_node.py` (own DDS domains, localhost only).
