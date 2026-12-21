"""What the tablet server keeps of the live view while recording (vista_mapeo in socialtech_tablet: one message per FAST-LIO2 scan, its wall and floor cells
and the pose), so a tablet that connects late draws everything seen so far (vista_todo), and how many scans came in the last second (senal)."""
import collections
import math
import random
import time

CAMINO_M = 0.2     # one point of the path drawn every 20 cm at most
APAISADO = 1.1     # = LANDSCAPE_RATIO of tools/slam_bench/floor_level.py (make_map.sh's turn), so the live view turns like the map it becomes
GIRO_BIN = 0.10    # m: two cells (make_map.sh uses 5 cm on points; on a 5 cm grid that would favour 0 degrees)
GIRO_MIN = 200     # wall cells before the view turns at all
GIRO_PTS = 1500    # wall cells used: pure Python, in a thread, every few seconds


def giro(celdas, actual=0.0):
    """Degrees to turn the live view (counterclockwise) so the walls lie on the axes and the plan is landscape: what make_map.sh does to the map it
    builds (floor_level.refine_yaw, then a quarter turn if it is APAISADO times taller than wide). FAST-LIO2's world, where the cells are, starts where
    Voxel-SLAM's does (the chair at the start of the recording), so the view comes out as the finished map will. celdas: wall cells [x_cm, y_cm];
    actual: the turn in use. Of the two straight turns a quarter apart, the one nearer `actual` stays unless the plan is APAISADO times taller than
    wide with it: a room about as tall as wide, growing while recording, does not flip back and forth."""
    if len(celdas) < GIRO_MIN:
        return float(actual)
    pts = [((x + 2.5) / 100, (y + 2.5) / 100) for x, y in celdas[::max(1, len(celdas) // GIRO_PTS)]]

    def girados(a):
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        return [c * x - s * y for x, y in pts], [s * x + c * y for x, y in pts]

    def nitidez(a):           # the sum of squared histogram counts along both axes: long straight walls on a row or a column score most
        return sum(sum(n * n for n in collections.Counter(math.floor(u / GIRO_BIN) for u in us).values()) for us in girados(a))

    mejor = max((a for a in range(-44, 46, 2)), key=nitidez)
    mejor = max((mejor + k / 5 for k in range(-10, 11)), key=nitidez)
    otro = mejor + 90
    if abs((otro - actual + 180) % 360 - 180) < abs((mejor - actual + 180) % 360 - 180):
        mejor, otro = otro, mejor
    us, vs = (sorted(u) for u in girados(mejor))
    ancho, alto = (u[int(0.99 * (len(u) - 1))] - u[int(0.01 * (len(u) - 1))] for u in (us, vs))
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
        """Up to GIRO_PTS wall cells for giro(), copied here: giro runs in a thread while scans keep coming."""
        p = list(self.pared)
        return random.sample(p, GIRO_PTS) if len(p) > GIRO_PTS else p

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
