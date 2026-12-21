"""What the tablet server keeps of the live view while recording (vista_mapeo in socialtech_tablet: one message per FAST-LIO2 scan, its wall and floor cells
and the pose), so a tablet that connects late draws everything seen so far (vista_todo), and how many scans came in the last second (senal)."""
import collections
import math
import time

import numpy as np

CAMINO_M = 0.2     # one point of the path drawn every 20 cm at most
APAISADO = 1.1     # = LANDSCAPE_RATIO of tools/slam_bench/floor_level.py (make_map.sh's turn), so the live view turns like the map it becomes
GIRO_BIN = 0.10    # m: two cells (make_map.sh uses 5 cm on points; on a 5 cm grid that would favour 0 degrees)
GIRO_MIN = 200     # wall cells before the view turns at all
GIRO_PTS = 40000   # wall cells used at most (an even pick of them beyond): ~0.1 s per 22,000 on the board, in a thread every few seconds
GIRO_MARGEN = 0.02  # a new turn must score this much better than the one in use: two almost equal ones would swap back and forth


def giro(celdas, actual=0.0):
    """Degrees to turn the live view (counterclockwise) so the walls lie on the axes and the plan is landscape: what make_map.sh does to the map it
    builds (floor_level.refine_yaw, then a quarter turn if it is APAISADO times taller than wide). FAST-LIO2's world, where the cells are, starts where
    Voxel-SLAM's does (the chair at the start of the recording), so the view comes out as the finished map will. celdas: wall cells [x_cm, y_cm];
    actual: the turn in use. It stays unless another scores GIRO_MARGEN better; of the two straight turns a quarter apart, the one nearer `actual` stays
    unless the plan is APAISADO times taller than wide with it: a room about as tall as wide, growing while recording, does not flip back and forth."""
    if len(celdas) < GIRO_MIN:
        return float(actual)
    p = (np.asarray(celdas, float) + 2.5) / 100

    def girados(a):
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        return c * p[:, 0] - s * p[:, 1], s * p[:, 0] + c * p[:, 1]

    def nitidez(a):           # the sum of squared histogram counts along both axes: long straight walls on a row or a column score most
        return sum(float((np.bincount(((u - u.min()) / GIRO_BIN).astype(int)) ** 2).sum()) for u in girados(a))

    mejor = max(range(-44, 46), key=nitidez)
    mejor = max((mejor + k / 10 for k in range(-10, 11)), key=nitidez)
    sigue = (actual + 45) % 90 - 45           # the turn in use, as a turn within a quarter
    if nitidez(mejor) < (1 + GIRO_MARGEN) * nitidez(sigue):
        mejor = sigue
    otro = mejor + 90
    if abs((otro - actual + 180) % 360 - 180) < abs((mejor - actual + 180) % 360 - 180):
        mejor, otro = otro, mejor
    ancho, alto = (float(np.ptp(np.percentile(u, [1, 99]))) for u in girados(mejor))
    return round(otro if alto > APAISADO * ancho else mejor, 1)


class Acumulado:
    def __init__(self, reloj=time.monotonic):
        self.reloj = reloj
        self.vaciar()

    def vaciar(self):
        self.pared, self.suelo, self.camino, self._t, self.giro = set(), set(), [], collections.deque(), 0.0

    def poner_giro(self, g):
        """A new turn of the view; under a degree from the one in use it is ignored, or the tablets would redraw everything for nothing."""
        if abs((g - self.giro + 180) % 360 - 180) >= 1.0:
            self.giro = g

    def muestra(self):
        """The wall cells for giro() (up to GIRO_PTS, evenly picked), copied here: giro runs in a thread while scans keep coming."""
        p = sorted(self.pared)
        return p[::-(-len(p) // GIRO_PTS)] if p else p

    def anadir(self, msg):
        now = self.reloj()
        self._t.append(now)
        while self._t[0] <= now - 1.0:
            self._t.popleft()
        self.pared.update(map(tuple, msg.get("pared") or ()))
        self.suelo.update(map(tuple, msg.get("suelo") or ()))
        p = msg.get("pose")
        if p and (not self.camino or math.dist(self.camino[-1], (p["x"], p["y"])) >= CAMINO_M - 1e-9):
            self.camino.append([round(p["x"], 2), round(p["y"], 2)])
        return {**msg, "senal": len(self._t), "giro": self.giro}

    def todo(self):
        return {"tipo": "vista_todo", "pared": sorted(map(list, self.pared)), "suelo": sorted(map(list, self.suelo)), "camino": list(self.camino), "giro": self.giro}
