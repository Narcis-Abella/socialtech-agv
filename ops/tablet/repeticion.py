"""A mapping run of the real robot, played back for `tablet_host.py --simulado --demo FOLDER`. FOLDER is a map of ops/make_map.sh: map.pgm, map.yaml (with
its T_map_world rows) and vs/run/alidarState.txt, the Voxel-SLAM trajectory (t x y z qx qy qz qw ..., 10 poses a second, in the SLAM's world frame).

Repeticion moves along that trajectory and casts rays over the finished plan from each pose: the scans of the live view while recording (vista_mapeo, with
FAST-LIO2, in the robot), without a LiDAR. Rutas plans the fake chair's trips on the same plan."""
import bisect
import heapq
import math
import re
from pathlib import Path

import mapas

DESCONOCIDO, LIBRE = 205, 206       # map.pgm as pgm_a_png reads it: below 90 a wall, from 206 free
ACELERADO = 4                       # recording seconds per second
ALCANCE_M, RAYOS = 8.0, 180
RADIO_M = 0.35                      # half the Tracer's length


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


class Rutas:
    """Trips for the fake chair: A* on the plan at 10 cm, walls grown by the chair's radius. ruta(desde, hasta) -> the points after `desde`, the last one `hasta`."""

    def __init__(self, rep, celda_m=0.1):
        res, (ox, oy) = rep.meta["resolucion"], rep.meta["origen"]
        self.ox, self.oy, self.c = ox, oy, celda_m
        n = max(1, round(celda_m / res))
        self.W, self.H = rep.w // n, rep.h // n
        muros = {((c // n), (rep.h - 1 - r) // n) for r in range(rep.h) for c in range(rep.w) if rep.plano[r * rep.w + c] < 90}
        k = math.ceil(RADIO_M / celda_m)
        disco = [(i, j) for i in range(-k, k + 1) for j in range(-k, k + 1) if math.hypot(i, j) * celda_m <= RADIO_M]
        mal = {(x + i, y + j) for x, y in muros for i, j in disco}
        libres = {((c // n), (rep.h - 1 - r) // n) for r in range(0, rep.h, n) for c in range(0, rep.w, n) if rep.plano[r * rep.w + c] >= LIBRE}
        self.libres = (libres - mal) | {self._en(x, y) for _, x, y, _ in rep.poses}      # where the real robot drove there is room, however narrow the door looks

    def _en(self, x, y):
        return int((x - self.ox) / self.c), int((y - self.oy) / self.c)

    def _celda(self, p):
        c = self._en(*p)
        return c if c in self.libres else min(self.libres, key=lambda q: math.dist(q, c))

    def _recta(self, a, b):
        n = max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 2
        return all((round(a[0] + (b[0] - a[0]) * i / n), round(a[1] + (b[1] - a[1]) * i / n)) in self.libres for i in range(n + 1))

    def ruta(self, desde, hasta):
        a, b = self._celda(desde), self._celda(hasta)
        coste, previo, cola = {a: 0.0}, {}, [(0.0, a)]
        while cola:
            _, q = heapq.heappop(cola)
            if q == b:
                break
            for i in (-1, 0, 1):
                for j in (-1, 0, 1):
                    s = (q[0] + i, q[1] + j)
                    g = coste[q] + math.hypot(i, j)
                    if s in self.libres and g < coste.get(s, math.inf):
                        coste[s], previo[s] = g, q
                        heapq.heappush(cola, (g + math.dist(s, b), s))
        if b not in coste:
            raise ValueError("No encuentro ningún camino hasta ese lugar")
        celdas = [b]
        while celdas[-1] != a:
            celdas.append(previo[celdas[-1]])
        celdas.reverse()
        pts, i = [], 0
        while i < len(celdas) - 1:                  # the farthest cell in a straight free line, again and again
            i = next(j for j in range(len(celdas) - 1, i, -1) if j == i + 1 or self._recta(celdas[i], celdas[j]))
            pts.append((self.ox + (celdas[i][0] + 0.5) * self.c, self.oy + (celdas[i][1] + 0.5) * self.c))
        return pts[:-1] + [tuple(hasta)]
