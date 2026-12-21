// The tablet's link to the chair: one WebSocket to tablet_host.py (/ws). orden() sends an order and resolves with the server's answer; the "estado",
// "mapas", "conexion", "vista" and "vista_todo" (the live view while recording) events carry what the server pushes. A heartbeat goes every 500 ms while the socket is open: if it stops for 1.5 s during a
// trip, the chair stops (tablet_core.py); latir(f) makes it conditional (the call page beats only during its own call, when it shows PARAR). The socket
// reconnects by itself every second.
'use strict';
const Robot = (() => {
  const handlers = {estado: [], mapas: [], conexion: [], vista: [], vista_todo: []};
  const pend = new Map();
  let ws = null, id = 0, latido = 0, url = null, debeLatir = () => true;

  const emit = (ev, data) => handlers[ev].forEach(f => f(data));
  const send = m => { if (ws && ws.readyState === 1) ws.send(JSON.stringify(m)); };

  function conectar(u) {
    url = u;
    ws = new WebSocket(url);
    ws.onopen = () => { latido = setInterval(() => { if (debeLatir()) send({orden: 'latido'}); }, 500); emit('conexion', true); };
    ws.onmessage = e => {
      let m;
      try { m = JSON.parse(e.data); } catch (err) { return; }
      if (m.tipo === 'respuesta') {
        const p = pend.get(m.id);
        if (p) { pend.delete(m.id); p(m); }
      } else if (handlers[m.tipo]) emit(m.tipo, m);
    };
    ws.onclose = () => {
      clearInterval(latido);
      pend.forEach(p => p({ok: false, error: 'Sin conexión con la silla'}));
      pend.clear();
      emit('conexion', false);
      setTimeout(() => conectar(url), 1000);
    };
    ws.onerror = () => {};
  }

  function orden(nombre, args = {}) {
    return new Promise(res => {
      if (!ws || ws.readyState !== 1) return res({ok: false, error: 'Sin conexión con la silla'});
      const i = ++id;
      pend.set(i, res);
      send({orden: nombre, id: i, ...args});
      setTimeout(() => { if (pend.has(i)) { pend.delete(i); res({ok: false, error: 'La silla no responde'}); } }, 60000);
    });
  }

  const on = (ev, f) => handlers[ev].push(f);
  const latir = f => { debeLatir = f; };
  return {conectar, orden, on, latir};
})();
