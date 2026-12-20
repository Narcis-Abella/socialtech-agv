"""What the tablet server keeps of the live view while recording (vista_mapeo in socialtech_tablet: one message per FAST-LIO2 scan, its wall and floor cells
and the pose), so a tablet that connects late draws everything seen so far (vista_todo), and how many scans came in the last second (senal)."""
import collections
import math
import time

CAMINO_M = 0.2     # one point of the path drawn every 20 cm at most


class Acumulado:
    def __init__(self, reloj=time.monotonic):
        self.reloj = reloj
        self.vaciar()

    def vaciar(self):
        self.pared, self.suelo, self.camino, self._t = set(), set(), [], collections.deque()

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
        return {**msg, "senal": len(self._t)}

    def todo(self):
        return {"tipo": "vista_todo", "pared": sorted(map(list, self.pared)), "suelo": sorted(map(list, self.suelo)), "camino": list(self.camino)}
