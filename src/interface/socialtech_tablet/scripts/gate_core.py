"""stop_gate's logic without ROS: the last link before the base. It passes the collision monitor's velocity through, or a zero.

It stops for two reasons and releases for one. "tablet": tablet_bridge asked (the STOP button, or the tablet's heartbeat lost during a trip). "sin_bridge":
tablet_bridge itself went silent (no /tablet/alive for alive_timeout_s) while the chair was being driven: nobody could press STOP any more. Only an explicit
release from the bridge (on_stop(t, False)) lets velocities through again; a bridge that comes back does not, because the person at the tablet has to see why
the chair stopped first. A chair standing still never stops for a silent bridge: the base is not moving and Nav2 restarts after the bridge (respawned) does.
With require_alive False (the tablet off: TABLET=0) the gate only obeys explicit stops and is otherwise a pass-through."""
ZERO = (0.0, 0.0)


class Gate:
    def __init__(self, alive_timeout_s=1.0, require_alive=True):
        self.alive_timeout_s = alive_timeout_s
        self.require_alive = require_alive
        self.parada = False
        self.motivo = ""
        self._t_alive = None
        self._moviendo = False

    def _bridge_mudo(self, t):
        return self.require_alive and (self._t_alive is None or t - self._t_alive > self.alive_timeout_s)

    def _parar(self, motivo):
        if not self.parada:
            self.parada, self.motivo = True, motivo

    def on_alive(self, t):
        self._t_alive = t

    def on_stop(self, t, parar):
        if parar:
            self._parar("tablet")
        else:
            self.parada, self.motivo = False, ""

    def on_cmd(self, t, v):
        self._moviendo = v != ZERO
        if self._moviendo and self._bridge_mudo(t):
            self._parar("sin_bridge")
        return ZERO if self.parada else (float(v[0]), float(v[1]))

    def tick(self, t):
        """True while the node must keep publishing zero (20 Hz): stopped, including a stop found here because the input went quiet mid-motion."""
        if self._moviendo and self._bridge_mudo(t):
            self._parar("sin_bridge")
        return self.parada
