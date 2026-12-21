"""A mapping run of the real robot, played back for `tablet_host.py --simulado --demo FOLDER`. FOLDER is a map of ops/make_map.sh: map.pgm, map.yaml (with
its T_map_world rows) and vs/run/alidarState.txt, the Voxel-SLAM trajectory (t x y z qx qy qz qw ..., 10 poses a second, in the SLAM's world frame).

Repeticion moves along that trajectory and casts rays over the finished plan from each pose: the scans of the live view while recording (vista_mapeo, with
FAST-LIO2, in the robot), without a LiDAR. rutas.Rutas plans the fake chair's trips on the same plan."""
import bisect
import math
import re
from pathlib import Path

import mapas

DESCONOCIDO, LIBRE = 205, 206       # map.pgm as pgm_a_png reads it: below 90 a wall, from 206 free
ACELERADO = 4                       # recording seconds per second
ALCANCE_M, RAYOS = 8.0, 180
RADIO_M = 0.29                      # half the Tracer's width (Nav2's footprint is 0.70 x 0.58 m): it goes through a door forwards


class Repeticion:
    def __init__(self, carpeta):
        carpeta = Path(carpeta)
        self.meta = mapas.leer_yaml(carpeta / "map.yaml")
        self.w, self.h, self.plano = mapas.leer_pgm((carpeta / "map.pgm").read_bytes())
        rows = re.findall(r"^# \[(.*)\]", (carpeta / "map.yaml").read_text(), re.M)
        (a, b, c, d), (e, f, g, i) = ([float(v) for v in r.split(",")] for r in rows[:2])
        self.poses = []             # (seconds, x, y, yaw) in the map frame
        for line in (carpeta / "vs" / "run" / "alidarState.txt").read_text().splitlines():
            t, x, y, z, qx, qy, qz, qw = map(float, line.split()[:8])
            ux, uy, uz = 1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy + qz * qw), 2 * (qx * qz - qy * qw)      # the sensor's x axis: forward
            self.poses.append((t, a * x + b * y + c * z + d, e * x + f * y + g * z + i,
                               math.atan2(e * ux + f * uy + g * uz, a * ux + b * uy + c * uz)))
        t0 = self.poses[0][0]
        self.poses = [(t - t0, x, y, yaw) for t, x, y, yaw in self.poses]
        self._ts = [p[0] for p in self.poses]

    def pose_en(self, segundos):
        """Where the robot was `segundos` into the recording (the last pose; after the end, where it ended)."""
        i = max(0, bisect.bisect_right(self._ts, segundos) - 1)
        _, x, y, yaw = self.poses[i]
        return {"x": x, "y": y, "yaw": yaw}

    def barrido(self, segundos):
        """What the LiDAR sees from there, as vista_mapeo sends it (socialtech_tablet): one ray every 2 degrees over the finished plan, up to ALCANCE_M;
        the first wall cell a ray meets is "pared", the free cells before it "suelo". Cells of 5 cm, [x_cm, y_cm] of their lower-left corner."""
        p = self.pose_en(segundos)
        (ox, oy), res, w, h, plano = self.meta["origen"], self.meta["resolucion"], self.w, self.h, self.plano
        cx, cy = (p["x"] - ox) / res, h - (p["y"] - oy) / res
        pared, suelo = set(), set()
        for k in range(RAYOS):
            dx, dy = math.cos(k * math.tau / RAYOS), math.sin(k * math.tau / RAYOS)
            px, py = cx, cy
            for _ in range(int(ALCANCE_M / res)):
                c, r = int(px), int(py)
                if not (0 <= c < w and 0 <= r < h):
                    break
                v = plano[r * w + c]
                celda = (math.floor((ox + (c + 0.5) * res) * 20) * 5, math.floor((oy + (h - r - 0.5) * res) * 20) * 5)
                if v < 90:
                    pared.add(celda)
                    break
                if v >= LIBRE:
                    suelo.add(celda)
                px += dx
                py += dy
        return {"tipo": "vista", "t": segundos, "pose": p, "pared": sorted(map(list, pared)), "suelo": sorted(map(list, suelo))}
