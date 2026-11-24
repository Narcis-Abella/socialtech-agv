"""tablet_bridge's logic without ROS: what the tablet is told about localization and the trip, from what gn_supervisor and Nav2 publish.

ubicacion(): /gn_supervisor/state (a JSON string, gn_supervisor_node.publish_state) to the three words the tablet shows. MONITOR and VERIFYING do not hold
navigation, so the chair is "ok"; CONFIRMING and RELOCALIZING hold it while the supervisor works ("ubicandose"); FAILED holds it until an operator pose or a
retry ("perdida"). Anything else (no message yet, a state this code does not know) is "desconocida" rather than a guess.

Viaje: one NavigateToPose goal as the tablet sees it. Nav2's feedback has no "blocked" flag, so "esperando" (the "there is something in front, I wait"
message) is inferred: a recovery behaviour started (number_of_recoveries went up), or distance_remaining has not dropped 5 cm in 3 s."""
import json
import math

OK, UBICANDOSE, PERDIDA, DESCONOCIDA = "ok", "ubicandose", "perdida", "desconocida"
_ESTADOS = {"MONITOR": OK, "VERIFYING": OK, "CONFIRMING": UBICANDOSE, "RELOCALIZING": UBICANDOSE, "FAILED": PERDIDA}
PROGRESO_M = 0.05
SIN_PROGRESO_S = 3.0


def ubicacion(estado_supervisor):
    try:
        d = json.loads(estado_supervisor)
        estado = _ESTADOS[d["state"]]
    except (TypeError, ValueError, KeyError):
        return DESCONOCIDA, ""
    return estado, str(d.get("reason", ""))


def yaw_a_quaternion(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def diezmar(puntos, maximo=100):
    """At most `maximo` points of a path for drawing, the first and the last always kept."""
    n = len(puntos)
    if n <= maximo:
        return [[float(x), float(y)] for x, y in puntos]
    paso = (n - 1) / (maximo - 1)
    return [[float(puntos[round(i * paso)][0]), float(puntos[round(i * paso)][1])] for i in range(maximo)]


class Viaje:
    def __init__(self):
        self._estado = None
        self._metros = self._segundos = 0.0
        self._ref = None            # (t, metres) of the last real progress
        self._recuperaciones = 0
        self._esperando_rec = False

    @property
    def activo(self):
        return self._estado in ("en_camino", "esperando")

    def empezar(self, t):
        self._estado, self._metros, self._segundos = "en_camino", 0.0, 0.0
        self._ref, self._recuperaciones, self._esperando_rec = None, 0, False

    def feedback(self, t, metros, segundos, recuperaciones):
        if not self.activo:
            return
        self._metros, self._segundos = float(metros), float(segundos)
        if self._ref is None or metros <= self._ref[1] - PROGRESO_M:
            self._ref, self._esperando_rec = (t, metros), False
        if recuperaciones > self._recuperaciones:
            self._recuperaciones, self._esperando_rec = recuperaciones, True
        self._estado = "esperando" if self._esperando_rec or t - self._ref[0] >= SIN_PROGRESO_S else "en_camino"

    def terminar(self, t, exito):
        self._estado = "llegado" if exito else "fallido"
        if exito:
            self._metros = self._segundos = 0.0

    def cancelar(self):
        self._estado = None

    def estado(self):
        if self._estado is None:
            return None
        return {"estado": self._estado, "metros_restantes": self._metros, "segundos_restantes": self._segundos}
