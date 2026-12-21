// The tablet's screens. Everything about the chair comes from the server (R.estado, R.mapas, robot.js); this file only draws it and sends orders.
// Local to the tablet: the screen preferences (theme, language, letter size, name), the technician unlock, and the two mock-ups not wired to the chair
// yet (camera with person following, seat height), marked "Maqueta" on screen.
'use strict';
const $ = id => document.getElementById(id);
const esc = s => String(s ?? '').replace(/[&<>"']/g, c => ({'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'}[c]));
const bonito = n => String(n ?? '').replace(/_/g, ' ');
const SPEEDS = {calm: {v: .3, es: 'Tranquila'}, normal: {v: .5, es: 'Normal'}, fast: {v: .6, es: 'Rápida'}};
const VOLTIOS_BAJOS = 23.0;     // the Tracer's pack is 24 V nominal; below this the tablet suggests charging (assumed until the team gives the real curve)

const T = {
  es: {home: 'Inicio', stop: 'PARAR', hello: 'Hola', where: '¿A dónde vamos?', mapTile: 'Mapear un recinto', mapTileSub: 'Crear el mapa de un sitio nuevo',
       setTile: 'Ajustes', setTileSub: 'Idioma, perfil y mapas', camTile: 'Cámara', camTileSub: 'Ver lo que hay delante y seguir a una persona',
       locating: 'Me estoy ubicando…', lost: 'Perdida', unknown: 'Sin datos', tech: 'Técnico'},
  en: {home: 'Home', stop: 'STOP', hello: 'Hi', where: 'Where are we going?', mapTile: 'Map a building', mapTileSub: 'Create the map of a new place',
       setTile: 'Settings', setTileSub: 'Language, profile and maps', camTile: 'Camera', camTileSub: 'See what is ahead and follow a person',
       locating: 'Finding where I am…', lost: 'Lost', unknown: 'No data', tech: 'Technician'},
  ca: {home: 'Inici', stop: 'ATURA', hello: 'Hola', where: 'On anem?', mapTile: 'Mapejar un recinte', mapTileSub: 'Crear el mapa d’un lloc nou',
       setTile: 'Ajustos', setTileSub: 'Idioma, perfil i mapes', camTile: 'Càmera', camTileSub: 'Veure què hi ha davant i seguir una persona',
       locating: 'M’estic situant…', lost: 'Perduda', unknown: 'Sense dades', tech: 'Tècnic'}
};
const t = k => (T[S.lang] && T[S.lang][k]) || T.es[k] || k;

const ICON = {
  pin: '<path d="M12 22s7-6.5 7-12a7 7 0 1 0-14 0c0 5.5 7 12 7 12z"/><circle cx="12" cy="10" r="2.5"/>',
  map: '<path d="M3 6l6-2 6 2 6-2v14l-6 2-6-2-6 2z"/><path d="M9 4v14M15 6v14"/>',
  gear: '<circle cx="12" cy="12" r="3.2"/><path d="M12 2.5v3M12 18.5v3M2.5 12h3M18.5 12h3M5.3 5.3l2.1 2.1M16.6 16.6l2.1 2.1M5.3 18.7l2.1-2.1M16.6 7.4l2.1-2.1"/>',
  lock: '<rect x="5" y="11" width="14" height="10" rx="2"/><path d="M8 11V7a4 4 0 0 1 8 0v4"/>',
  user: '<circle cx="12" cy="8" r="4"/><path d="M4 21c1-4 4.5-6 8-6s7 2 8 6"/>',
  globe: '<circle cx="12" cy="12" r="9"/><path d="M3 12h18M12 3c3 3.5 3 14.5 0 18M12 3c-3 3.5-3 14.5 0 18"/>',
  eye: '<path d="M2 12s4-7 10-7 10 7 10 7-4 7-10 7S2 12 2 12z"/><circle cx="12" cy="12" r="3"/>',
  height: '<path d="M12 3v18M7.5 7.5L12 3l4.5 4.5M7.5 16.5L12 21l4.5-4.5"/>',
  up: '<path d="M12 19V5M6 11l6-6 6 6"/>', down: '<path d="M12 5v14M6 13l6 6 6-6"/>',
  wrench: '<path d="M14.7 6.3a4 4 0 0 0-5.4 5.4L3 18l3 3 6.3-6.3a4 4 0 0 0 5.4-5.4l-2.5 2.5-2.5-2.5z"/>',
  bolt: '<path d="M13 2L4 14h7l-1 8 9-12h-7z"/>',
  camera: '<path d="M3 8a2 2 0 0 1 2-2h2l2-2h6l2 2h2a2 2 0 0 1 2 2v10a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2z"/><circle cx="12" cy="13" r="4"/>',
  wifi: '<path d="M2 8.5a15 15 0 0 1 20 0M5 12a10 10 0 0 1 14 0M8.5 15.5a5 5 0 0 1 7 0"/><circle cx="12" cy="19" r="1"/>'
};
const ic = (n, cls = 'i') => `<svg class="${cls}" viewBox="0 0 24 24">${ICON[n]}</svg>`;

// ------------------------------------------------------------------ state
const R = {estado: null, mapas: [], conectado: false, simulado: false};
const prefs = (() => { try { return JSON.parse(localStorage.getItem('iqs-prefs') || '{}'); } catch (e) { return {}; } })();
const S = {
  view: 'home', sel: null, setTab: 'perfil', modal: null, tech: false, pin: null, nuevoLugar: null, escala: {},
  lang: prefs.lang || 'es', big: !!prefs.big, sound: prefs.sound !== false, user: prefs.user || 'Jorge', speed: prefs.speed || 'normal',
  theme: (() => { try { return localStorage.getItem('iqs-tema') || 'dark'; } catch (e) { return 'dark'; } })(),
  mapping: null,          // {paso: 'preparar' | 'curso' | 'listo', nombre, mapa}
  vioPerdida: false,      // the chair got lost during the trip under way: once localized, offer to go on
  maxMetros: 0,           // the longest remaining distance seen on this trip, for the progress bar
  cam: {on: false, people: [], sel: null, follow: false, lost: false, leaving: false, finding: false, t: 0, scroll: 0, nextId: 1, spawn: 0},
  seat: {h: 48, mine: 48, min: 42, max: 68, moving: 0, target: null}
};
// /llamar: the same page on another device (a phone), to call the chair to where you are. It draws only the call view.
const LLAMAR = location.pathname === '/llamar';
if (LLAMAR) { S.view = 'llamar'; document.title = 'Llamar a la silla'; }
S.llamar = {punto: null, est: null, aviso: null};      // where you tapped (metres), what the server estimated for it, and why your last call ended
let APARATO = null;
function aparato() {                       // this device's id: the server tells "your call" from someone else's
  if (APARATO) return APARATO;
  try { APARATO = localStorage.getItem('iqs-aparato'); } catch (e) {}
  if (!APARATO) { APARATO = Math.random().toString(36).slice(2, 12); try { localStorage.setItem('iqs-aparato', APARATO); } catch (e) {} }
  return APARATO;
}
const silla = () => E().silla || null;
const miLlamada = () => !!silla() && silla().aparato === aparato() && ['buscando', 'ocupada'].includes(silla().estado);
function guardarPrefs() {
  try { localStorage.setItem('iqs-prefs', JSON.stringify({lang: S.lang, big: S.big, sound: S.sound, user: S.user, speed: S.speed})); } catch (e) {}
}

const E = () => R.estado || {};
const activeMap = () => R.mapas.find(m => m.nombre === E().mapa) || null;
const navegando = () => E().modo === 'navegar';
const ubicada = () => E().ubicacion === 'ok';
const parado = () => !!E().parada;
const viaje = () => E().viaje || null;
const viajeActivo = () => !!viaje() && ['en_camino', 'esperando', 'pausado'].includes(viaje().estado);

function toast(msg) {
  document.querySelectorAll('.toast').forEach(e => e.remove());
  const d = document.createElement('div'); d.className = 'toast'; d.textContent = msg; $('screen').appendChild(d);
  setTimeout(() => d.remove(), 3200);
}
async function ord(nombre, args = {}) {
  const r = await Robot.orden(nombre, args);
  if (!r.ok && r.error && nombre !== 'sim') toast(r.error);
  return r;
}
function fmtMin(s) { return s < 60 ? 'menos de 1 min' : `unos ${Math.ceil(s / 60)} min`; }
function fmtTime(s) { if (s == null) return '—'; s = Math.max(0, Math.round(s)); if (s < 60) return `${s} s`; return `${Math.round(s / 60)} min`; }
function reloj(s) { s = Math.max(0, Math.floor(s || 0)); return `${String(Math.floor(s / 60)).padStart(2, '0')}:${String(s % 60).padStart(2, '0')}`; }
const num = (v, d = 1) => Number(v).toLocaleString('es-ES', {minimumFractionDigits: d, maximumFractionDigits: d});

// ------------------------------------------------------------------ the plan
function mapaSVG(m, {sel = null, clickable = false, ruta = null, toque = false, tu = null} = {}) {
  const W = m.ancho, H = m.alto, res = m.resolucion, [ox, oy] = m.origen;
  const P = (x, y) => [(x - ox) / res, H - (y - oy) / res];
  let [x0, y0, x1, y1] = m.encuadre ? [m.encuadre[0], m.encuadre[1], m.encuadre[0] + m.encuadre[2], m.encuadre[1] + m.encuadre[3]] : [0, 0, W, H];
  for (const p of m.lugares) { const [px, py] = P(p.x, p.y), d = 1 / res; [x0, y0, x1, y1] = [Math.min(x0, px - d), Math.min(y0, py - d), Math.max(x1, px + d), Math.max(y1, py + d)]; }
  const k = S.escala[S.view] ? 0.7 / S.escala[S.view] : Math.max(x1 - x0, y1 - y0) / 1000;    // names about 13 px on any screen, phone or iPad (render measures the plan's scale)
  const nombre = (txt, px, y) => {          // a name by a side of the plan is written inwards, not cut by the edge
    const mitad = txt.length * 5 * k;      // about half its width (a letter is ~10 marker units)
    return `<text y="${y}"${px - x0 < mitad ? ' x="-12" style="text-anchor:start"' : x1 - px < mitad ? ' x="12" style="text-anchor:end"' : ''}>${esc(txt)}</text>`;
  };
  const pins = m.lugares.map((p, i) => {
    const [px, py] = P(p.x, p.y);
    return `<g class="pin ${p.nombre === sel ? 'sel' : ''}" ${clickable ? `onclick="pickPlace(${i})"` : ''} transform="translate(${px} ${py}) scale(${k})"><circle r="11"/>${nombre(p.nombre, px, -20)}</g>`;
  }).join('');
  let rob = '';
  const pose = E().pose;
  if (pose && navegando()) {
    const [px, py] = P(pose.x, pose.y);
    rob = `<g id="rob" transform="translate(${px} ${py}) rotate(${-pose.yaw * 180 / Math.PI}) scale(${k})"><circle r="34" class="halo"/><circle r="15" class="rob"/><path d="M5 -8 L17 0 L5 8z" class="robdir"/></g>`;
  }
  let lin = '';
  if (ruta && ruta.length > 1) {
    const pts = ruta.map(([x, y]) => P(x, y).join(',')).join(' ');
    lin = `<polyline class="route" style="stroke-width:${6 * k}" points="${pts}"/><polyline class="flow" style="stroke-width:${2.5 * k};stroke-dasharray:${2 * k} ${16 * k}" points="${pts}"/>`;
  }
  let yo = '';
  if (tu) { const [px, py] = P(tu.x, tu.y); yo = `<g class="pin sel tu" transform="translate(${px} ${py}) scale(${k})"><circle r="13"/>${nombre(tu.texto || 'Tú', px, -22)}</g>`; }
  return `<svg class="map" viewBox="${x0} ${y0} ${x1 - x0} ${y1 - y0}" preserveAspectRatio="xMidYMid meet" ${toque ? 'onclick="tocarPlano(evt)"' : ''}><clipPath id="marco"><rect x="${x0}" y="${y0}" width="${x1 - x0}" height="${y1 - y0}"/></clipPath><image class="plano" clip-path="url(#marco)" href="/mapas/${encodeURIComponent(m.nombre)}.png" x="0" y="0" width="${W}" height="${H}"/>${lin}${pins}${rob}${yo}</svg>`;
}
function lugarCercano(m, pose, maxM = 3) {
  if (!m || !pose) return null;
  let best = null, bd = Infinity;
  for (const p of m.lugares) { const d = Math.hypot(p.x - pose.x, p.y - pose.y); if (d < bd) { bd = d; best = p; } }
  return bd <= maxM ? best : null;
}

// ------------------------------------------------------------------ top bar
function renderTop() {
  if (LLAMAR) { $('top').innerHTML = `<div class="brand">${LOGO}<span class="sep"></span><b class="titulo">Llamar a la silla</b></div>`; return; }
  const e = E();
  const [cls, txt] = !R.conectado ? ['bad', 'Sin conexión'] : !navegando() ? ['warn', {grabar: 'Grabando recorrido', procesar: 'Creando el mapa', cambiando: 'Cambiando de modo'}[e.modo] || 'En reposo']
    : e.ubicacion === 'ok' ? ['ok', ''] : e.ubicacion === 'ubicandose' ? ['warn', t('locating')] : e.ubicacion === 'perdida' ? ['bad', t('lost')] : ['bad', t('unknown')];
  const b = e.bateria;
  $('top').innerHTML = `
    ${S.view !== 'home' ? `<button class="back" onclick="nav('home')"><svg class="i" viewBox="0 0 24 24"><path d="M15 5l-7 7 7 7"/></svg>${t('home')}</button>` : ''}
    <div class="brand">${LOGO}<span class="sep"></span><div class="place-now"><b>${esc(bonito(e.mapa) || '—')}</b>${txt ? `<span><i class="dot ${cls}"></i>${txt}</span>` : ''}</div></div>
    ${S.cam.follow ? `<span class="chip follow">${ic('camera')} Siguiendo a Persona ${S.cam.sel}</span>` : ''}
    ${S.tech ? `<span class="chip tech">${ic('wrench')} ${t('tech')}</span>` : ''}
    <div class="spacer"></div>
    ${b ? `<div class="batt ${b.voltios < VOLTIOS_BAJOS ? 'low' : ''}">${ic('bolt')} ${b.porcentaje != null ? `Batería ${Math.round(b.porcentaje)} %` : S.tech ? num(b.voltios) + ' V' : b.voltios < VOLTIOS_BAJOS ? 'Batería baja' : 'Batería bien'}</div>` : ''}
    <button class="stopbtn" onclick="pressStop()" ${R.conectado ? '' : 'disabled'}><span class="oct"></span>${t('stop')}</button>`;
}
let LOGO = '';

function nav(v) {
  S.nuevoLugar = null;
  if (v === 'goto' && viajeActivo()) v = 'travel';
  if (v !== 'cam' && S.view === 'cam' && !S.cam.follow) camOff(true);
  if (v === 'map' && !S.mapping && !['grabar', 'procesar'].includes(E().modo)) return startMapping();
  S.view = v; render();
}

// ------------------------------------------------------------------ views
function bannerHTML() {
  const e = E();
  if (!R.conectado) return '';
  if (e.error) return `<div class="banner bad">${esc(e.error)}</div>`;
  if (navegando() && e.ubicacion === 'ubicandose') return `<div class="banner warn"><span class="spin"></span>Me estoy ubicando en «${esc(bonito(e.mapa))}». Deja la silla quieta unos segundos.</div>`;
  if (navegando() && e.ubicacion === 'perdida') return `<div class="banner bad">No sé dónde estoy. No me moveré sola hasta ubicarme.</div>`;
  if (e.bateria && e.bateria.voltios < VOLTIOS_BAJOS) return `<div class="banner bad">${ic('bolt')} Batería baja${S.tech ? ` (${num(e.bateria.voltios)} V)` : ''}. Conviene cargarla.</div>`;
  if (S.cam.follow) return `<div class="banner ok">${ic('camera')} Siguiendo a Persona ${S.cam.sel}.<button class="btn" onclick="nav('cam')">Ver cámara</button></div>`;
  if (viajeActivo()) return `<div class="banner ok">${viaje().tipo === 'llamada' ? 'Voy a buscar a alguien.' : `Vamos hacia ${esc(viaje().lugar)}.`}<button class="btn" onclick="nav('goto')">Ver viaje</button></div>`;
  if (silla() && silla().estado === 'ocupada') return `<div class="banner ok">La silla está ocupada: nadie la puede llamar. Cuando quede vacía, déjala libre.<button class="btn" onclick="dejarLibre('home')">Dejar la silla libre</button></div>`;
  if (e.modo === 'grabar' || e.modo === 'procesar') return `<div class="banner warn">${e.modo === 'grabar' ? 'Grabando el recorrido del recinto.' : 'Creando el mapa.'}<button class="btn" onclick="nav('map')">Ver</button></div>`;
  return '';
}
function todayLine() {
  const date = new Date().toLocaleDateString({es: 'es-ES', ca: 'ca-ES', en: 'en-GB'}[S.lang], {weekday: 'long', day: 'numeric', month: 'long'});
  const d = date.charAt(0).toUpperCase() + date.slice(1), e = E();
  let fact;
  if (!R.conectado) fact = 'No hay conexión con la silla.';
  else if (e.modo === 'grabar') fact = 'La silla está grabando un recorrido.';
  else if (e.modo === 'procesar') fact = 'La silla está creando un mapa.';
  else if (!navegando()) fact = 'La silla está en reposo.';
  else if (!ubicada()) fact = 'La silla se está ubicando en el mapa.';
  else {
    const p = lugarCercano(activeMap(), e.pose);
    fact = `La silla está <b>${p ? 'en ' + esc(p.nombre) : 'en ' + esc(bonito(e.mapa))}</b>.`;
  }
  return `${d} · ${fact}`;
}
function viewHome() {
  const banner = bannerHTML();
  return `<div class="pad">
    <h1 class="greet">${t('hello')}, ${esc(S.user)}.</h1><p class="today">${todayLine()}</p>
    ${banner}
    <div class="homegrid ${S.tech ? '' : 'sencillo'} ${banner ? 'withbanner' : ''}">
      <div class="tile" onclick="nav('goto')"><div class="ico">${ic('pin')}</div><h2>${t('where')}</h2><p class="mute" aria-hidden="true"></p></div>
      ${S.tech ? `<div class="tile" onclick="nav('map')"><div class="ico">${ic('map')}</div><h2>${t('mapTile')}</h2><p class="mute">${t('mapTileSub')}</p></div>
      <div class="tile" onclick="nav('cam')"><span class="lock">Maqueta</span><div class="ico">${ic('camera')}</div><h2>${t('camTile')}</h2><p class="mute">${t('camTileSub')}</p></div>` : ''}
      <div class="tile" onclick="nav('settings')"><div class="ico">${ic('gear')}</div><h2>${t('setTile')}</h2><p class="mute">${t('setTileSub')}</p></div>
    </div></div>`;
}

function porQueNoIr() {
  if (!R.conectado) return 'No hay conexión con la silla.';
  if (!navegando()) return 'La silla no está en modo navegar.';
  if (parado()) return 'La silla está parada: pulsa Seguir primero.';
  if (E().ubicacion === 'ubicandose') return 'Espera: me estoy ubicando.';
  if (!ubicada()) return 'No sé dónde estoy: primero tengo que ubicarme.';
  return '';
}
function viewGoto() {
  const m = activeMap();
  if (!m) return `<div class="pad"><h2>¿A dónde vamos?</h2><p class="mute" style="font-size:17px">${R.mapas.length ? 'Elige un mapa en Ajustes → Mapas para empezar.' : 'Aún no hay ningún mapa. Crea uno en Ajustes → Mapas.'}</p></div>`;
  const sel = m.lugares.find(p => p.nombre === S.sel);
  const pose = E().pose;
  let go = `<p class="mute" style="font-size:17px">${m.lugares.length ? 'Elige un lugar de la lista o tócalo en el plano.' : 'Este mapa aún no tiene lugares: añádelos en Ajustes → Mapas → Lugares.'}</p>`;
  if (sel) {
    const why = porQueNoIr();
    const d = pose ? Math.hypot(sel.x - pose.x, sel.y - pose.y) : null;
    go = `<h3 style="font-size:22px">${esc(sel.nombre)}</h3><p class="mute" style="font-size:16px;margin-bottom:12px">${d != null ? `A unos ${Math.round(d)} m` : '&nbsp;'}</p>
      <button class="btn pri huge" style="width:100%" ${why ? 'disabled' : ''} onclick="startTrip()">Ir</button>${why ? `<div class="why">${why}</div>` : ''}`;
  }
  return `<div class="goto"><div class="side">
      <div class="hd"><h2>Ir a…</h2>
        ${R.mapas.length > 1 ? `<select class="sel" onchange="switchMap(this.value)">${R.mapas.map(x => `<option value="${esc(x.nombre)}" ${x.nombre === m.nombre ? 'selected' : ''}>${esc(bonito(x.nombre))}</option>`).join('')}</select>` : ''}</div>
      <div class="places">${m.lugares.map((p, i) => { const d = pose ? Math.hypot(p.x - pose.x, p.y - pose.y) : null;
        return `<button class="place ${p.nombre === S.sel ? 'on' : ''}" onclick="pickPlace(${i})"><span class="pi">${ic('pin')}</span><span>${esc(p.nombre)}<small>${d != null ? Math.round(d) + ' m' : '&nbsp;'}</small></span></button>`; }).join('')}</div>
      <div class="go">${go}</div></div>
    <div class="mapwrap">${mapaSVG(m, {sel: S.sel, clickable: true})}</div></div>`;
}
function pickPlace(i) { const m = activeMap(); if (m && m.lugares[i]) { S.sel = m.lugares[i].nombre; render(); } }
async function switchMap(nombre) {
  if (nombre === E().mapa) return;
  toast(`Cambiando a «${bonito(nombre)}»… la silla se volverá a ubicar`);
  S.sel = null;
  await ord('usar_mapa', {mapa: nombre});
}
async function startTrip() {
  if (!S.sel) return;
  S.maxMetros = 0; S.queda = null; S.vioPerdida = false;
  const r = await ord('ir_a', {lugar: S.sel});
  if (r.ok) { S.view = 'travel'; render(); }
}

function viewTravel() {
  const m = activeMap(), v = viaje(), e = E();
  if (!v || !m) return `<div class="pad"><h2>No hay ningún viaje en marcha</h2><button class="btn pri" style="margin-top:16px" onclick="nav('goto')">Ir a un lugar</button></div>`;
  let card;
  if (v.estado === 'llegado' && v.tipo === 'llamada') {
    card = `<div class="trip"><h2 style="font-size:28px">He llegado. Siéntate y elige a dónde vamos</h2>
      <div class="row"><button class="btn pri" onclick="acabarViaje('goto')">Elegir destino</button><button class="btn" onclick="dejarLibre('home')">Dejar la silla libre</button></div></div>`;
  } else if (v.estado === 'llegado') {
    card = `<div class="trip"><h2 style="font-size:28px">Has llegado a ${esc(v.lugar)}</h2>
      <div class="row"><button class="btn pri" onclick="acabarViaje('goto')">Ir a otro sitio</button><button class="btn" onclick="acabarViaje('home')">Inicio</button></div>
      <button class="btn ghost" onclick="dejarLibre('home')">Dejar la silla libre</button></div>`;
  } else if (v.estado === 'fallido') {
    card = `<div class="trip"><h2 style="font-size:26px">${v.tipo === 'llamada' ? 'No he podido llegar hasta quien me llamó' : `No he podido llegar a ${esc(v.lugar)}`}</h2><p class="mute">Puede que el camino esté bloqueado.</p>
      <div class="row"><button class="btn pri" onclick="ord('seguir')">Intentarlo otra vez</button><button class="btn danger" onclick="acabarViaje('goto')">Cancelar</button></div></div>`;
  } else {
    if (v.metros_restantes != null) { S.maxMetros = Math.max(S.maxMetros, v.metros_restantes); S.queda = v.metros_restantes; }
    const queda = v.metros_restantes != null ? v.metros_restantes : v.estado === 'pausado' ? S.queda : null;   // paused, Nav2 says nothing: what was left
    const pct = S.maxMetros && queda != null ? Math.min(100, 100 * (1 - queda / S.maxMetros)) : 0;
    const [cls, msg] = v.estado === 'esperando' ? ['warn', 'Hay algo delante. Espero a que se aparte…'] : v.estado === 'pausado' ? ['paused', 'En pausa. Pulsa Reanudar para seguir.'] : ['ok', 'En camino. Todo bien.'];
    card = `<div class="trip">
      <span class="lbl">${v.tipo === 'llamada' ? 'Voy a buscar a alguien' : 'Yendo a'}</span><h2 style="font-size:30px;margin:0">${esc(v.lugar)}</h2>
      <p style="font-size:18px;font-weight:600">${queda != null ? `Quedan ${Math.round(queda)} m${v.metros_restantes != null ? ` · unos ${fmtTime(v.segundos_restantes)}` : ''}` : '&nbsp;'}</p>
      <div class="bar"><i style="width:${pct}%"></i></div>
      <div class="status ${cls}"><span class="d"></span><span>${msg}</span></div>
      <div class="row"><button class="btn" style="flex:1" onclick="ord('${v.estado === 'pausado' ? 'seguir' : 'pausar'}')">${v.estado === 'pausado' ? 'Reanudar' : 'Pausar'}</button>
        <button class="btn danger" style="flex:1" onclick="acabarViaje('goto')">Cancelar viaje</button></div></div>`;
  }
  let over = '';
  if (v.estado === 'pausado' && !parado()) {
    if (e.ubicacion === 'perdida') over = `<div class="over"><div class="dialog"><h2>No sé dónde estoy</h2><p class="mute" style="font-size:18px">Me he parado por seguridad. Déjame quieta: intento ubicarme sola.</p>
        <div class="row"><button class="btn" onclick="acabarViaje('goto')">Cancelar viaje</button></div></div></div>`;
    else if (e.ubicacion === 'ubicandose') over = `<div class="over"><div class="dialog"><span class="spin" style="width:46px;height:46px;border-width:5px;color:var(--acc)"></span><h2>Ubicándome…</h2><p class="mute" style="font-size:18px">No me muevas durante unos segundos.</p></div></div>`;
    else if (S.vioPerdida && ubicada()) over = `<div class="over"><div class="dialog"><h2>Ya sé dónde estoy</h2><p class="mute" style="font-size:18px">¿Seguimos hacia ${esc(v.lugar)}?</p>
        <div class="row"><button class="btn pri huge" onclick="seguirTrasPerderse()">Seguir</button><button class="btn" onclick="acabarViaje('goto')">Cancelar viaje</button></div></div></div>`;
  }
  return `<div class="mapwrap">${mapaSVG(m, {sel: v.lugar, ruta: v.ruta})}${card}${over}</div>`;
}
async function acabarViaje(a) { await ord('cancelar'); S.vioPerdida = false; S.sel = null; nav(a); }
async function dejarLibre(a) { const r = await ord('dejar_libre'); if (r.ok) await acabarViaje(a); }
async function seguirTrasPerderse() { S.vioPerdida = false; await ord('seguir'); }

// ------------------------------------------------------------------ calling the chair (/llamar)
function viewLlamar() {
  const m = activeMap(), s = silla(), v = viaje();
  if (!m || !s) return `<div class="goto llamar sinmapa"><div class="side"><h2>Ahora no se puede llamar</h2><p class="mute">${!R.conectado ? 'No hay conexión con la silla.' : esc((s && s.motivo) || 'La silla no tiene ningún mapa activo.')}</p>
    <button class="btn pri huge" disabled>Llamar a la silla aquí</button></div></div>`;
  const mia = miLlamada(), {punto, est} = S.llamar;
  const llegaria = !punto ? '' : est && est.error ? `<p class="why">${esc(est.error)}</p>` : est && est.segundos != null ? `<p class="tiempo">Llegaría a ti en ${fmtMin(est.segundos)}</p>` : '';
  let h;
  if (mia && s.estado === 'buscando') {
    const [cls, msg] = v && v.estado === 'esperando' ? ['warn', 'Hay algo delante. Espera a que se aparte…'] : v && v.estado === 'pausado' ? ['paused', 'En pausa.'] : ['ok', 'En camino.'];
    h = `<span class="lbl">Tu llamada</span><h2>Viene hacia ti</h2>
      <p class="tiempo">${s.queda_s != null ? `Llega en ${fmtMin(s.queda_s)}` : '&nbsp;'}</p>
      <div class="status ${cls}"><span class="d"></span><span>${msg}</span></div>
      ${v && v.estado === 'pausado' ? `<button class="btn pri huge" onclick="ord('seguir')">Seguir</button>` : `<button class="stopbtn parar" onclick="ord('parar')"><span class="oct"></span>PARAR</button>`}
      <button class="btn" onclick="cancelarLlamada()">Cancelar llamada</button>`;
  } else if (mia) {
    h = `<span class="lbl">Tu llamada</span><h2>La silla te espera</h2><p class="mute">Siéntate y elige a dónde vais en la pantalla de la silla.</p>
      <button class="btn" onclick="cancelarLlamada()">Ya no la necesito</button>`;
  } else {
    const txt = {libre: ['La silla está libre', m.lugares.length ? '¿Dónde estás?' : 'Toca en el plano dónde estás.'],
      buscando: ['Va a buscar a alguien', 'Ahora no se puede llamar.'],
      transportando: ['Transportando a alguien', `${s.de ? `De ${esc(s.de)} a ` : 'A '}${esc(s.a)}.`],
      ocupada: ['Ocupada', `Ha llegado a ${esc(s.a)}; espera a que la dejen libre.`],
      no_disponible: ['Ahora no se puede llamar', esc(s.motivo)]}[s.estado];
    const why = s.estado !== 'libre' ? '' : !punto ? 'Elige primero dónde estás.' : !est ? 'Calculando…' : '';
    h = `${S.llamar.aviso ? `<div class="status warn"><span class="d"></span><span>${S.llamar.aviso}</span></div>` : ''}<h2>${txt[0]}</h2><p class="mute">${txt[1]}</p>
      ${s.estado === 'libre' && m.lugares.length ? `<div class="sitios">${m.lugares.map((p, i) => `<button class="btn ${S.llamar.lugar === p.nombre ? 'on' : ''}" onclick="estoyEn(${i})">${esc(p.nombre)}</button>`).join('')}</div>
      <p class="mute otro">¿En otro sitio? Tócalo en el plano.</p>` : ''}
      ${s.estado === 'transportando' && s.queda_s != null ? `<p class="tiempo">Libre en ${fmtMin(s.queda_s)}</p>` : ''}${llegaria}
      <button class="btn pri huge" ${s.estado === 'libre' && est && est.segundos != null ? '' : 'disabled'} onclick="llamarAqui()">Llamar a la silla aquí</button>${why ? `<div class="why mute">${why}</div>` : ''}`;
  }
  const ruta = v && ['en_camino', 'esperando'].includes(v.estado) ? v.ruta : null;
  return `<div class="goto llamar"><div class="mapwrap">${mapaSVG(m, {sel: s.estado === 'transportando' ? s.a : S.llamar.lugar || null, ruta, toque: !mia, tu: S.llamar.lugar ? null : punto})}</div><div class="side">${h}</div></div>`;
}
function tocarPlano(ev) {                  // a tap on the plan, in metres: a new place on the places screen; on /llamar where you are, and its estimate
  const m = activeMap(), svg = ev.currentTarget, q = svg.createSVGPoint();
  q.x = ev.clientX; q.y = ev.clientY;
  const p = q.matrixTransform(svg.getScreenCTM().inverse());
  const punto = {x: m.origen[0] + p.x * m.resolucion, y: m.origen[1] + (m.alto - p.y) * m.resolucion};
  if (S.view === 'places') { S.nuevoLugar = punto; return render(); }
  S.llamar = {punto, est: null};
  render(); estimarAhora();
}
function estoyEn(i) {                     // a place from the list: no plan to read
  const p = activeMap().lugares[i];
  S.llamar = {punto: {x: p.x, y: p.y}, lugar: p.nombre, est: null};
  render(); estimarAhora();
}
async function estimarAhora() {
  const P = S.llamar.punto;
  if (!P || !R.conectado || miLlamada()) return;
  const r = await Robot.orden('estimar', P);
  if (S.llamar.punto !== P) return;        // tapped somewhere else meanwhile
  S.llamar.est = r.ok ? {segundos: r.segundos} : {error: r.error};
  render();
}
async function llamarAqui() { if (!S.llamar.punto) return; S.llamar.aviso = null; await ord('llamar', {...S.llamar.punto, aparato: aparato()}); }
async function cancelarLlamada() { await ord('cancelar_llamada', {aparato: aparato()}); S.llamar.est = null; estimarAhora(); }
if (LLAMAR) { setInterval(estimarAhora, 3000); Robot.latir(miLlamada); }   // a phone left open in a pocket must not keep the chair going: only whoever called, who has PARAR at hand

// ------------------------------------------------------------------ mapping with the remote
const PASOS = ['1 · Preparar', '2 · Grabar el recorrido', '3 · Crear el mapa', '4 · Poner lugares'];
const pasos = n => `<div class="steps">${PASOS.map((s, i) => `<span class="${i + 1 === n ? 'on' : i + 1 < n ? 'done' : ''}">${s}</span>`).join('')}</div>`;
function startMapping() {
  if (viajeActivo()) return toast('Termina o cancela el viaje antes de mapear');
  if (S.cam.follow) return toast('Primero deja de seguir a la persona');
  S.mapping = {paso: 'preparar', nombre: 'Recinto nuevo'};
  S.view = 'map'; render();
}
function viewMap() {
  const e = E(), M = S.mapping || {paso: 'curso'};
  if (e.modo === 'grabar' && e.grabacion) {
    return viewGrabando(e.grabacion, e.grabacion.fase === 'quieta');
  }
  if (e.modo === 'procesar' && e.procesado) {
    return `<div class="pad" style="max-width:860px">${pasos(3)}
      <h1>Creando el mapa…</h1><p class="mute" style="font-size:18px">Tarda unos minutos. Puedes dejar la tablet.</p>
      <div class="indet"><i></i></div><p style="font-size:18px;font-weight:600">${esc(e.procesado.ultima_linea || '…')}</p>
      <p class="mute">Llevo ${reloj(e.procesado.segundos)}</p></div>`;
  }
  if (M.paso === 'listo') {
    return `<div class="pad" style="max-width:860px">${pasos(4)}
      <h1>Mapa listo</h1><p class="mute" style="font-size:18px">«${esc(bonito(M.mapa))}» ya está en uso. Ahora lleva la silla con el mando a cada sitio importante y guárdalo.</p>
      <div class="row" style="margin-top:24px"><button class="btn pri huge" onclick="S.mapping=null;S.view='places';render()">Poner lugares</button><button class="btn ghost" onclick="S.mapping=null;nav('home')">Más tarde</button></div></div>`;
  }
  if (M.paso === 'preparar') {
    return `<div class="pad" style="max-width:860px">${pasos(1)}
      <h1>Mapear un recinto</h1><p class="mute" style="font-size:18px">Vas a recorrer el sitio con la silla, llevándola con su mando, para que aprenda cómo es.</p>
      <div class="field" style="margin-top:22px"><label>Nombre del recinto</label><input class="txt" id="mapname" value="${esc(M.nombre)}" oninput="S.mapping.nombre=this.value"></div>
      <div class="tips">
        <div class="tip"><b>1</b><span>Al empezar, deja la silla <strong>quieta unos segundos</strong> mientras se calibra.</span></div>
        <div class="tip"><b>2</b><span>Llévala <strong>con el mando, despacio</strong>, entrando en cada sala que quieras usar luego.</span></div>
        <div class="tip"><b>3</b><span>Al acabar, <strong>vuelve al punto de partida</strong>: así el mapa cierra bien.</span></div>
      </div>
      <div class="row"><button class="btn pri huge" onclick="empezarMapeado()">Empezar mapeado</button><button class="btn ghost" onclick="S.mapping=null;nav('home')">Cancelar</button></div></div>`;
  }
  return `<div class="pad"><h2>${e.modo === 'cambiando' ? 'Preparando la silla…' : 'No se está mapeando'}</h2><p class="mute" style="font-size:17px">${e.error ? esc(e.error) : ''}</p>
    <button class="btn pri" style="margin-top:16px" onclick="S.mapping=null;startMapping()">Mapear un recinto</button></div>`;
}
// The recording screen: the live view (vista_mapeo in the robot, one message per FAST-LIO2 scan, 10 a second), the clock and the buttons. This HTML does not
// change with every state, or the canvases would be wiped: pintarGrabacion() updates its parts after each render.
function viewGrabando(g, quieta) {
  return `<div class="rec"><div class="mapwrap vista"><canvas id="v-fondo"></canvas><canvas id="v-barrido"></canvas><span class="vprev">Vista previa</span></div>
    <div class="recside"><span class="lbl">${PASOS[1]}</span>
      <h3><span class="recdot"></span>Grabando «${esc(bonito(g.nombre))}»</h3>
      <div class="reloj" id="g-reloj"></div>
      <p style="font-size:18px;font-weight:600">${quieta ? 'No muevas la silla: se está calibrando' : 'Muévela con el mando por todo el recinto'}</p>
      <p class="mute" style="font-size:15px">${quieta ? 'Son solo unos segundos.' : 'Despacio, entrando en cada sala que quieras usar. Al acabar, vuelve al punto de partida.'}</p>
      <p class="senal" id="v-senal"></p>
      <button class="btn pri huge" style="margin-top:auto" onclick="terminarMapeado()">Terminar</button><button class="btn ghost" onclick="descartarMapeado()">Descartar</button></div></div>`;
}
function pintarGrabacion() {
  const g = E().grabacion;
  if (!g || !$('v-fondo')) return;
  $('g-reloj').textContent = reloj(g.segundos);
  const [cls, txt] = textoSenal();
  $('v-senal').textContent = txt; $('v-senal').className = 'senal ' + cls;
  pintarVista();
}

// ------------------------------------------------------------------ the live view while recording
// V keeps every 5 cm cell seen ("x,y" in cm, their lower-left corner), the path, the chair and the last scan. Two canvases: below, what was seen (only ever
// added to); above, the current scan in the route's green, the path and the chair, redrawn with every scan. The frame fits itself: when something seen falls
// outside it, it is computed again and everything is redrawn from V.
// Stray cells (reflections, things seen through a window, sensor noise) come in small groups on their own; a wall is a long run of touching cells. A cell is
// drawn, in the frame and in the current scan, once its group (cells under 10 cm apart: union-find in V.padre, V.tam, V.miembros) has GRUPO_MIN cells: a
// group that grows, or joins a big one, shows up then. V.vistas holds the cells drawn; the frame fits them, the path and the chair.
// Everything is drawn turned by V.giro degrees (the server's vista.giro): the walls straight and the plan landscape, as make_map.sh will leave the map.
const GRUPO_MIN = 100;   // cells, 5 m of wall. On the board's replay of a 6 min run the building is one group of 21,447 and no stray group has more than 47
const vacia = () => ({pared: new Set(), suelo: new Set(), padre: new Map(), tam: new Map(), miembros: new Map(), vistas: new Set(), camino: [], pose: null, barrido: null,
  senal: 0, tUlt: 0, tGo: 0, caja: null, giro: 0, c: 1, s: 0});
const V = {nombre: null, lienzo: null, ...vacia()};
const vistaNueva = nombre => Object.assign(V, {nombre, ...vacia()});
function ponerGiro(g) {             // a new turn: the frame and everything drawn start again
  if (g === V.giro) return;
  const a = g * Math.PI / 180;
  Object.assign(V, {giro: g, c: Math.cos(a), s: Math.sin(a), caja: null});
}
const G = (x, y) => [V.c * x - V.s * y, V.s * x + V.c * y];   // metres seen -> metres drawn
const centro = k => { const c = k.indexOf(','); return [(+k.slice(0, c) + 2.5) / 100, (+k.slice(c + 1) + 2.5) / 100]; };
function raiz(k) {
  let r = k;
  while (V.padre.get(r) !== r) r = V.padre.get(r);
  while (k !== r) { const p = V.padre.get(k); V.padre.set(k, r); k = p; }
  return r;
}
function anadirCelda(k, esPared) {  // -> the cells to draw now ("x,y")
  const set = esPared ? V.pared : V.suelo;
  if (set.has(k)) return [];
  set.add(k);
  if (V.padre.has(k)) return esPared && V.vistas.has(k) ? [k] : [];   // seen as floor before: now drawn as a wall
  V.padre.set(k, k); V.tam.set(k, 1); V.miembros.set(k, [k]);
  const c = k.indexOf(','), x = +k.slice(0, c), y = +k.slice(c + 1), nuevas = [];
  for (let dx = -10; dx <= 10; dx += 5) for (let dy = -10; dy <= 10; dy += 5) {
    const n = (x + dx) + ',' + (y + dy);
    if (!V.padre.has(n)) continue;
    let a = raiz(n), b = raiz(k);
    if (a === b) continue;
    if (V.tam.get(a) < V.tam.get(b)) [a, b] = [b, a];          // the smaller group joins the bigger
    const ta = V.tam.get(a), tb = V.tam.get(b), t = ta + tb;
    V.padre.set(b, a); V.tam.set(a, t); V.tam.delete(b);
    if (t >= GRUPO_MIN) {                                     // big now: the cells of the side that was small are drawn
      for (const [r, tr] of [[a, ta], [b, tb]]) if (tr < GRUPO_MIN) nuevas.push(...V.miembros.get(r));
      V.miembros.delete(a);
    } else V.miembros.get(a).push(...V.miembros.get(b));
    V.miembros.delete(b);
  }
  nuevas.forEach(n => V.vistas.add(n));
  return nuevas;
}
function textoSenal() {
  const ahora = performance.now();
  if (!V.tUlt) return V.tGo && ahora - V.tGo > 15000 ? ['mal', 'Vista no disponible: la grabación sigue'] : ['', 'Preparando la vista…'];
  if (ahora - V.tUlt > 2000) return ['mal', 'Sin datos del LiDAR'];
  return V.senal >= 9 ? ['bien', 'Señal del LiDAR: bien'] : ['mal', 'Señal del LiDAR: mal'];
}
function encuadrar(W, H) {
  let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
  const mete = (x, y) => { x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y); };
  for (const k of V.vistas) mete(...G(...centro(k)));
  V.camino.forEach(([x, y]) => mete(...G(x, y)));
  if (V.pose) mete(...G(V.pose.x, V.pose.y));
  if (x0 === Infinity) x0 = x1 = y0 = y1 = 0;
  const M = 2, cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;                  // 2 m of margin: it does not reframe with every step
  const w = Math.max(x1 - x0 + 2 * M, 8), h = Math.max(y1 - y0 + 2 * M, 8), s = Math.min(W / w, H / h);
  V.caja = {x0: cx - W / s / 2, y0: cy - H / s / 2, x1: cx + W / s / 2, y1: cy + H / s / 2, s};
}
function pintarVista(nuevas = []) {
  const f = $('v-fondo'), b = $('v-barrido');
  if (!f || !b) return;
  const dpr = devicePixelRatio || 1, W = Math.round(f.clientWidth * dpr), H = Math.round(f.clientHeight * dpr);
  if (!W || !H) return;
  let todo = false;
  if (f !== V.lienzo || f.width !== W || f.height !== H) { V.lienzo = f; f.width = b.width = W; f.height = b.height = H; todo = true; }
  const fuera = (x, y) => { const [u, v] = G(x, y); return !V.caja || u < V.caja.x0 || u > V.caja.x1 || v < V.caja.y0 || v > V.caja.y1; };
  if (!V.caja || (V.pose && fuera(V.pose.x, V.pose.y)) || nuevas.some(k => fuera(...centro(k)))) { encuadrar(W, H); todo = true; }
  const {x0, y0, s} = V.caja, lado = Math.max(1, .05 * s);
  const P = (x, y) => { const [u, v] = G(x, y); return [(u - x0) * s, H - (v - y0) * s]; };
  const css = getComputedStyle(f.parentNode), color = n => css.getPropertyValue(n).trim();
  const cf = f.getContext('2d'), pared = color('--v-pared'), suelo = color('--v-suelo');
  const celda = k => { const [px, py] = P(...centro(k)); cf.fillStyle = V.pared.has(k) ? pared : suelo; cf.fillRect(px - lado / 2, py - lado / 2, lado, lado); };
  if (todo) { cf.clearRect(0, 0, W, H); V.vistas.forEach(celda); } else nuevas.forEach(celda);
  const cb = b.getContext('2d'), verde = color('--green');
  cb.clearRect(0, 0, W, H);
  if (V.camino.length > 1) {
    cb.strokeStyle = verde; cb.globalAlpha = .55; cb.lineWidth = 3 * dpr; cb.lineJoin = cb.lineCap = 'round';
    cb.beginPath(); V.camino.forEach(([x, y], i) => { const [px, py] = P(x, y); i ? cb.lineTo(px, py) : cb.moveTo(px, py); }); cb.stroke(); cb.globalAlpha = 1;
  }
  if (V.barrido) {
    const l = Math.max(2.5 * dpr, lado);
    cb.fillStyle = verde; cb.shadowColor = verde; cb.shadowBlur = 6 * dpr;
    for (const [x, y] of V.barrido.pared) {
      const k = x + ',' + y;
      if (!V.vistas.has(k)) continue;
      const [px, py] = P(...centro(k)); cb.fillRect(px - l / 2, py - l / 2, l, l);
    }
    cb.shadowBlur = 0;
  }
  if (V.pose) {
    const [px, py] = P(V.pose.x, V.pose.y);
    cb.save(); cb.translate(px, py); cb.rotate(-V.pose.yaw - V.giro * Math.PI / 180); cb.scale(dpr, dpr);
    cb.fillStyle = 'rgba(22,222,102,.22)'; cb.beginPath(); cb.arc(0, 0, 20, 0, Math.PI * 2); cb.fill();
    cb.fillStyle = '#fff'; cb.beginPath(); cb.arc(0, 0, 10, 0, Math.PI * 2); cb.fill();
    cb.fillStyle = color('--navy'); cb.beginPath(); cb.moveTo(3, -5); cb.lineTo(11, 0); cb.lineTo(3, 5); cb.closePath(); cb.fill();
    cb.restore();
  }
}
Robot.on('vista_todo', m => {
  vistaNueva(V.nombre);
  ponerGiro(m.giro || 0);
  m.pared.forEach(([x, y]) => anadirCelda(x + ',' + y, true));
  m.suelo.forEach(([x, y]) => anadirCelda(x + ',' + y, false));
  V.camino = m.camino.slice();
  V.lienzo = null; pintarVista();
});
Robot.on('vista', m => {
  ponerGiro(m.giro || 0);
  const nuevas = [];
  for (const [x, y] of m.suelo) nuevas.push(...anadirCelda(x + ',' + y, false));
  for (const [x, y] of m.pared) nuevas.push(...anadirCelda(x + ',' + y, true));
  if (m.pose) {
    const c = V.camino[V.camino.length - 1];
    if (!c || Math.hypot(m.pose.x - c[0], m.pose.y - c[1]) >= .2) V.camino.push([m.pose.x, m.pose.y]);
  }
  Object.assign(V, {pose: m.pose, barrido: m, senal: m.senal, tUlt: performance.now()});
  pintarVista(nuevas);
  if ($('v-senal')) { const [cls, txt] = textoSenal(); $('v-senal').textContent = txt; $('v-senal').className = 'senal ' + cls; }
});
function conPin(then) { if (S.tech && S.pin) return then(S.pin); askPin(then); }
function empezarMapeado() {
  const nombre = (S.mapping && S.mapping.nombre || '').trim();
  if (!nombre) return toast('Pon un nombre al recinto');
  conPin(async pin => {
    const r = await ord('empezar_mapeado', {nombre, pin});
    if (r.ok) { S.mapping = {paso: 'curso', nombre}; render(); }
  });
}
async function terminarMapeado() { S.mapping = {paso: 'curso'}; await ord('terminar_mapeado'); render(); }
function descartarMapeado() {
  confirmar('¿Descartar la grabación?', 'Se borrará el recorrido grabado.', 'Descartar', async () => { S.mapping = null; await ord('descartar_mapeado'); nav('home'); });
}

// ------------------------------------------------------------------ places: "Guardar aquí"
function viewPlaces() {
  const m = activeMap();
  if (!m) return `<div class="pad"><h2>Lugares</h2><p class="mute">Elige primero un mapa en Ajustes → Mapas.</p></div>`;
  const why = !R.conectado ? 'No hay conexión con la silla.' : !navegando() ? 'La silla no está en modo navegar.' : !ubicada() ? 'La silla no sabe dónde está: espera a que se ubique.' : '';
  const P = S.nuevoLugar;   // two ways to put a place: tap it on the plan, or drive the chair there with its remote
  return `<div class="rec" style="grid-template-columns:1fr 360px">
    <div class="mapwrap">${mapaSVG(m, {toque: true, tu: P && {...P, texto: 'Nuevo lugar'}})}</div>
    <div class="recside">
      <span class="lbl">${esc(bonito(m.nombre))}</span><h3>Lugares</h3>
      <p class="mute" style="font-size:15px">Toca en el plano dónde está el sitio, o lleva la silla con el mando hasta allí.</p>
      <button class="btn ${P ? 'pri' : ''}" ${P ? '' : 'disabled'} onclick="guardarPunto()">${ic('pin')} Guardar este punto</button>
      ${P && E().simulado ? `<button class="btn" onclick="llevarAqui()">Llevar la silla aquí (simulador)</button>` : ''}
      <button class="btn ${P ? '' : 'pri'}" ${why ? 'disabled' : ''} onclick="guardarAqui()">Guardar donde está la silla</button>
      ${why ? `<p class="why" style="color:var(--warn);font-weight:500">${why}</p>` : ''}
      <div class="plist">${m.lugares.map((p, i) => `<div>${esc(p.nombre)}<button onclick="quitarLugar(${i})">Quitar</button></div>`).join('') || '<p class="mute">Aún no hay lugares.</p>'}</div>
      <button class="btn ghost" style="margin-top:auto" onclick="nav('settings')">Volver</button>
    </div></div>`;
}
function guardarAqui() {
  const m = activeMap(), p = lugarCercano(m, E().pose, 0.5);
  if (p) toast(`Ya hay un lugar aquí: «${p.nombre}»`);
  askName('¿Cómo se llama este lugar?', `Lugar ${m ? m.lugares.length + 1 : 1}`, async nombre => { const r = await ord('guardar_lugar', {nombre}); if (r.ok) toast(`Guardado «${nombre}»`); });
}
function guardarPunto() {
  const m = activeMap(), P = S.nuevoLugar;
  if (!m || !P) return;
  askName('¿Cómo se llama este lugar?', `Lugar ${m.lugares.length + 1}`, async nombre => { const r = await ord('guardar_lugar', {nombre, ...P}); if (r.ok) { S.nuevoLugar = null; toast(`Guardado «${nombre}»`); render(); } });
}
async function llevarAqui() {             // the simulator's stand-in for the remote
  const r = await ord('sim', {que: 'llevar', ...S.nuevoLugar});
  if (r.ok) { S.nuevoLugar = null; render(); } else toast(r.error);
}
function quitarLugar(i) {
  const m = activeMap(); if (!m || !m.lugares[i]) return;
  const n = m.lugares[i].nombre;
  confirmar(`¿Quitar «${n}»?`, 'La silla ya no podrá ir a ese lugar.', 'Quitar', () => ord('borrar_lugar', {nombre: n}));
}

// ------------------------------------------------------------------ settings
function viewSettings() {
  if (!S.tech && S.setTab === 'silla') S.setTab = 'perfil';
  const tabs = [['perfil', 'user', 'Perfil'], ...(S.tech ? [['silla', 'height', 'Altura del asiento']] : []), ['idioma', 'globe', 'Idioma'], ['mapas', 'map', 'Mapas'], ['pantalla', 'eye', 'Pantalla y sonido'], ['tecnico', 'wrench', 'Modo técnico']];
  const e = E();
  let c = '';
  if (S.setTab === 'perfil') c = `<h2>Perfil</h2><p class="mute" style="margin-bottom:22px">Quien usa la silla.</p>
    <div class="field"><label>Nombre</label><input class="txt" value="${esc(S.user)}" oninput="S.user=this.value;guardarPrefs()"></div>
    ${S.tech ? `<div class="field"><label>Velocidad máxima</label><span class="maqueta">${ic('lock')} Maqueta: aún no conectada a la silla</span><div class="seg">${Object.entries(SPEEDS).map(([k, v]) => `<button class="${S.speed === k ? 'on' : ''}" onclick="S.speed='${k}';guardarPrefs();render()">${v.es} · ${v.v.toLocaleString('es-ES')} m/s</button>`).join('')}</div></div>` : ''}`;
  if (S.setTab === 'silla') c = viewSeat();
  if (S.setTab === 'idioma') c = `<h2>Idioma</h2><p class="mute" style="margin-bottom:22px">Por ahora cambian el menú, la barra de arriba y la pantalla de inicio.</p>
    <div class="langs">${[['es', 'Español'], ['ca', 'Català'], ['en', 'English']].map(([k, n]) => `<button class="lang ${S.lang === k ? 'on' : ''}" onclick="S.lang='${k}';guardarPrefs();render()">${n}</button>`).join('')}</div>`;
  if (S.setTab === 'mapas') c = `<h2>Mapas</h2><p class="mute" style="margin-bottom:22px">El mapa en uso es el que la silla usa para ubicarse y elegir destino.</p>
    ${R.mapas.map(m => { const enUso = m.nombre === e.mapa; return `<div class="maprow"><span class="nm">${esc(bonito(m.nombre))}<small>${m.lugares.length} ${m.lugares.length === 1 ? 'lugar' : 'lugares'} · ${esc(m.fecha)}</small></span>
      ${enUso ? `<span class="badge">En uso</span><button class="btn" onclick="S.view='places';render()">Lugares</button>` : `<button class="btn" onclick="switchMap(this.dataset.m)" data-m="${esc(m.nombre)}">Usar</button>`}
      <button class="btn danger" ${enUso ? 'disabled' : ''} onclick="borrarMapa(this.dataset.m)" data-m="${esc(m.nombre)}">${S.tech ? '' : ic('lock') + ' '}Borrar</button></div>`; }).join('') || '<p class="mute">Aún no hay mapas.</p>'}
    <button class="btn pri" style="margin-top:10px" onclick="startMapping()">${S.tech ? '+' : ic('lock')} Mapear un recinto nuevo</button>`;
  if (S.setTab === 'pantalla') c = `<h2>Pantalla y sonido</h2><p class="mute" style="margin-bottom:22px">Para que se lea y se oiga bien desde la silla.</p>
    <div class="field"><label>Aspecto</label><div class="seg">${[['dark', 'Oscuro'], ['light', 'Claro'], ['auto', 'Automático']].map(([k, n]) => `<button class="${S.theme === k ? 'on' : ''}" onclick="setTheme('${k}')">${n}</button>`).join('')}</div>
      <div class="help">Automático sigue al iPad: claro de día y oscuro de noche, si lo tienes así configurado.</div></div>
    <button class="toggle" role="switch" aria-checked="${S.big}" onclick="S.big=!S.big;guardarPrefs();render()">Letra más grande<span class="sw ${S.big ? 'on' : ''}"></span></button>
    <button class="toggle" role="switch" aria-checked="${S.sound}" onclick="S.sound=!S.sound;guardarPrefs();render()">Avisar con un sonido al llegar<span class="sw ${S.sound ? 'on' : ''}"></span></button>`;
  if (S.setTab === 'tecnico') {
    if (!S.tech) c = `<h2>Modo técnico</h2><p class="mute" style="margin-bottom:22px;font-size:17px">Para el equipo: mapear, borrar mapas y ver el estado de la silla.</p>
      <button class="btn pri huge" onclick="entrarTecnico()">${ic('lock')} Entrar con PIN</button>`;
    else {
      const ub = {ok: ['Ubicada · supervisor en MONITOR', 'okc'], ubicandose: ['Ubicándose (navegación retenida)', 'warnc'], perdida: ['Perdida (navegación retenida)', 'badc'], desconocida: ['Sin datos', 'warnc']}[e.ubicacion || 'desconocida'];
      c = `<h2>Diagnóstico</h2><p class="mute" style="margin-bottom:16px">Lo que dice la silla ahora mismo.</p>
        <table class="diag">
          <tr><td>Conexión con la silla</td><td class="${R.conectado ? 'okc' : 'badc'}">${R.conectado ? 'Conectada' : 'Sin conexión'}</td></tr>
          <tr><td>Programa de la silla (ROS)</td><td class="${e.ros ? 'okc' : 'warnc'}">${e.ros ? 'Respondiendo' : 'Sin respuesta'}</td></tr>
          <tr><td>Modo</td><td>${esc(e.modo || '—')}${e.mapa ? ' · ' + esc(bonito(e.mapa)) : ''}</td></tr>
          <tr><td>Localización</td><td class="${ub[1]}">${ub[0]}${e.motivo ? ` · ${esc(e.motivo)}` : ''}</td></tr>
          <tr><td>Batería</td><td class="${e.bateria && e.bateria.voltios < VOLTIOS_BAJOS ? 'badc' : 'okc'}">${e.bateria ? num(e.bateria.voltios) + ' V' : '—'}</td></tr>
          <tr><td>Parada</td><td class="${e.parada ? 'badc' : 'okc'}">${e.parada ? 'Sí' : 'No'}</td></tr>
          <tr><td>Último error</td><td>${esc(e.error || '—')}</td></tr>
        </table>
        ${R.simulado ? `<h3 style="margin-top:22px">Simular (silla de mentira)</h3><div class="row" style="flex-wrap:wrap;margin-top:8px">
          <button class="btn" onclick="ord('sim',{que:'obstaculo'})">Alguien se cruza</button><button class="btn" onclick="ord('sim',{que:'perdida'})">La silla se pierde</button>
          <button class="btn" onclick="ord('sim',{que:'bateria'})">Batería baja</button><button class="btn" onclick="simCamLost()">La persona seguida se va</button></div>` : ''}
        <div class="row" style="margin-top:18px"><button class="btn ghost" onclick="S.tech=false;S.pin=null;render()">Salir del modo técnico</button></div>`;
    }
  }
  return `<div class="set"><nav>${tabs.map(([k, i, l]) => `<button class="${S.setTab === k ? 'on' : ''}" onclick="S.setTab='${k}';render()">${ic(i)}${l}</button>`).join('')}</nav><div class="pad" style="max-width:780px">${c}</div></div>`;
}
function entrarTecnico() { askPin(async pin => { const r = await ord('comprobar_pin', {pin}); if (r.ok) { S.tech = true; S.pin = pin; render(); } }); }
function borrarMapa(nombre) {
  confirmar(`¿Borrar «${bonito(nombre)}»?`, 'Se guarda una copia en la placa, pero deja de salir en la tablet.', 'Borrar',
    () => conPin(async pin => { const r = await ord('borrar_mapa', {mapa: nombre, pin}); if (r.ok) toast('Mapa borrado'); }));
}

// ------------------------------------------------------------------ dialogs
function askPin(then) {
  let typed = '';
  const draw = () => {
    S.modal = () => `<div class="over"><div class="dialog"><h2>PIN del técnico</h2><p class="mute">Mapear y borrar mapas es solo para el equipo.</p>
      <div class="dots">${[0, 1, 2, 3].map(i => `<i class="${i < typed.length ? 'f' : ''}"></i>`).join('')}</div>
      <div class="pinpad">${[1, 2, 3, 4, 5, 6, 7, 8, 9, '', 0, '⌫'].map(k => k === '' ? '<span></span>' : `<button onclick="pinKey('${k}')">${k}</button>`).join('')}</div>
      <button class="btn ghost" onclick="S.modal=null;renderLayer()">Cancelar</button></div></div>`;
    renderLayer();
  };
  window.pinKey = k => {
    typed = k === '⌫' ? typed.slice(0, -1) : (typed + k).slice(0, 4); draw();
    if (typed.length === 4) { const pin = typed; S.modal = null; renderLayer(); then(pin); }
  };
  draw();
}
function askName(title, def, then) {
  S.modal = () => `<div class="over"><div class="dialog"><h2>${esc(title)}</h2><input class="txt" id="nm" value="${esc(def)}" maxlength="40">
    <div class="row"><button class="btn pri" onclick="window._nameThen($('nm').value)">Guardar</button><button class="btn ghost" onclick="S.modal=null;renderLayer()">Cancelar</button></div></div></div>`;
  window._nameThen = v => { S.modal = null; renderLayer(); v = v.trim(); if (v) then(v); };
  renderLayer(); setTimeout(() => { const i = $('nm'); if (i) { i.focus(); i.select(); } }, 30);
}
function confirmar(title, text, boton, then) {
  S.modal = () => `<div class="over"><div class="dialog"><h2>${esc(title)}</h2><p class="mute" style="font-size:17px">${esc(text)}</p>
    <div class="row"><button class="btn danger" onclick="window._okThen()">${esc(boton)}</button><button class="btn ghost" onclick="S.modal=null;renderLayer()">Cancelar</button></div></div></div>`;
  window._okThen = () => { S.modal = null; renderLayer(); then(); };
  renderLayer();
}

// ------------------------------------------------------------------ STOP
async function pressStop() { seatStop(); await ord('parar'); }
function stopLayer() {
  const v = viaje(), e = E();
  const tripOn = v && v.estado === 'pausado';
  return `<div class="over stopover"><div class="dialog"><div class="big">STOP</div><h2>Silla parada</h2>
    <p class="mute" style="font-size:18px">${e.error ? esc(e.error) + '. ' : ''}${tripOn ? 'El viaje está en espera. No me moveré hasta que lo digas.' : 'No me moveré hasta que lo digas.'}</p>
    <div class="row">${tripOn ? `<button class="btn pri huge" onclick="seguirTrasParar()">Seguir el viaje</button><button class="btn" onclick="cancelarTrasParar()">${LLAMAR ? 'Cancelar llamada' : 'Cancelar viaje'}</button>`
      : `<button class="btn pri huge" onclick="ord('soltar_parada')">Vale</button>`}</div></div></div>`;
}
async function seguirTrasParar() { const r = await ord('soltar_parada'); if (r.ok) { await esperar(() => !parado(), 3000); await ord('seguir'); } }
async function cancelarTrasParar() { await ord('soltar_parada'); if (LLAMAR) await cancelarLlamada(); else await acabarViaje('goto'); }
function esperar(cond, ms) {
  return new Promise(res => { const t0 = Date.now(); const f = () => (cond() || Date.now() - t0 > ms) ? res() : setTimeout(f, 50); f(); });
}

// ------------------------------------------------------------------ render
const lightQuery = matchMedia('(prefers-color-scheme: light)');
function applyTheme() {
  const th = S.theme === 'auto' ? (lightQuery.matches ? 'light' : 'dark') : S.theme;
  $('screen').dataset.theme = th; document.body.dataset.theme = th;
}
function setTheme(th) { S.theme = th; try { localStorage.setItem('iqs-tema', th); } catch (e) {} render(); }
lightQuery.addEventListener('change', () => { if (S.theme === 'auto') render(); });
let lastView = null, enterT = 0, lastHTML = '';
// The state arrives twice a second and redraws the screen; a finger on a button must not see that button replaced under it (the tap would be lost).
let dedoAbajo = false;
document.addEventListener('pointerdown', () => { dedoAbajo = true; }, true);
['pointerup', 'pointercancel'].forEach(ev => document.addEventListener(ev, () => { dedoAbajo = false; setTimeout(render, 0); }, true));
function render() {
  $('screen').classList.toggle('big', S.big);
  applyTheme();
  renderTop();
  const v = S.view;
  const html = v === 'llamar' ? viewLlamar() : v === 'home' ? viewHome() : v === 'goto' ? viewGoto() : v === 'travel' ? viewTravel() : v === 'map' ? viewMap() : v === 'places' ? viewPlaces() : v === 'cam' ? viewCam() : viewSettings();
  const el = $('view');
  const editing = el.contains(document.activeElement) && document.activeElement.tagName === 'INPUT';
  if (html !== lastHTML && !editing && !dedoAbajo) { el.innerHTML = html; lastHTML = html; if (v === 'cam' && S.cam.on) { camSig = ''; drawCam(); } }
  pintarGrabacion();
  const vk = v + (v === 'map' ? (E().modo || '') + (S.mapping ? S.mapping.paso : '') : '');
  if (vk !== lastView) { lastView = vk; el.classList.add('enter'); clearTimeout(enterT); enterT = setTimeout(() => el.classList.remove('enter'), 650); }
  renderLayer();
  const svg = el.querySelector('svg.map'), a = svg && svg.getScreenCTM() && svg.getScreenCTM().a;   // the plan's pixels per map pixel, as drawn
  if (a && !(Math.abs(a / S.escala[v] - 1) <= 0.05)) { S.escala[v] = a; render(); }   // first time on this screen, or it changed (rotated)
}
function renderLayer() {
  let h = '';
  if (!R.conectado) h = `<div class="conn">${ic('wifi')} Sin conexión con la silla. Reintentando…</div>`;
  if (R.conectado && parado() && (!LLAMAR || miLlamada())) h = stopLayer();
  else if (S.modal) h += S.modal();
  if ($('layer').innerHTML !== h) $('layer').innerHTML = h;
}

// ------------------------------------------------------------------ what the server pushes
let anterior = {};
Robot.on('estado', e => {
  const prev = anterior; anterior = e; R.estado = e;
  if (e.modo !== 'grabar' || !e.grabacion) V.nombre = null;                       // the next recording starts its live view empty
  else if (e.grabacion.nombre !== V.nombre) vistaNueva(e.grabacion.nombre);
  if (e.grabacion && e.grabacion.fase !== 'quieta' && !V.tGo) V.tGo = performance.now();
  const v = e.viaje;
  const activo = x => !!x && ['en_camino', 'esperando', 'pausado'].includes(x.estado);
  if ((activo(v) || activo(prev.viaje)) && e.ubicacion !== 'ok' && prev.ubicacion === 'ok') S.vioPerdida = true;
  if (S.mapping && S.mapping.paso === 'curso' && prev.modo === 'procesar' && e.modo === 'navegar') { S.mapping = {paso: 'listo', mapa: e.mapa}; S.view = 'map'; }
  if (S.view === 'travel' && !v) S.view = 'goto';
  const eraMia = prev.silla && prev.silla.estado === 'buscando' && prev.silla.aparato === aparato();
  if (LLAMAR && eraMia && v && v.tipo === 'llamada' && v.estado === 'fallido') S.llamar.aviso = 'La silla no ha podido llegar hasta ti. Puedes volver a llamarla.';
  if (!LLAMAR && v && v.tipo === 'llamada' && activo(v) && !(prev.viaje && prev.viaje.tipo === 'llamada')) S.view = 'travel';   // someone called the chair: its tablet shows where it goes
  if (prev.viaje && prev.viaje.estado !== 'llegado' && v && v.estado === 'llegado' && S.sound && (!LLAMAR || miLlamada())) pitido();
  mantenerPantalla(necesitaPantalla());
  render();
});
Robot.on('mapas', m => { R.mapas = m.mapas; render(); });

// A locked iPad stops running the page, the heartbeat stops and the chair stops after 1.5 s: while the chair is on a trip, following someone or recording,
// the screen is kept on (Screen Wake Lock, Safari 16.4+). The lock is lost when the page is hidden, so it is asked for again when it comes back.
let wakeLock = null, pidiendo = false;
async function mantenerPantalla(on) {
  if (!('wakeLock' in navigator) || pidiendo) return;
  try {
    pidiendo = true;
    if (on && !wakeLock) { wakeLock = await navigator.wakeLock.request('screen'); wakeLock.addEventListener('release', () => { wakeLock = null; }); }
    else if (!on && wakeLock) { const w = wakeLock; wakeLock = null; await w.release(); }
  } catch (e) { wakeLock = null; } finally { pidiendo = false; }
}
const necesitaPantalla = () => LLAMAR ? miLlamada() : viajeActivo() || S.cam.follow || E().modo === 'grabar';
document.addEventListener('visibilitychange', () => { if (document.visibilityState === 'visible') mantenerPantalla(necesitaPantalla()); });
Robot.on('conexion', async ok => {
  R.conectado = ok;
  if (ok) R.simulado = (await Robot.orden('sim', {que: 'ninguno'})).ok;
  render();
});
function pitido() {
  try { const a = new (window.AudioContext || window.webkitAudioContext)(), o = a.createOscillator(), g = a.createGain();
    o.frequency.value = 880; g.gain.setValueAtTime(.15, a.currentTime); g.gain.exponentialRampToValueAtTime(.001, a.currentTime + .4);
    o.connect(g).connect(a.destination); o.start(); o.stop(a.currentTime + .4); } catch (e) {}
}

// ------------------------------------------------------------------ seat height (mock-up, local to the tablet)
function seatBlocked(){
  if(parado()) return 'Parada con el botón PARAR.';
  if(viajeActivo()) return 'Solo se puede cambiar con la silla quieta: termina o cancela el viaje.';
  if(S.cam.follow) return 'Solo se puede cambiar con la silla quieta: deja de seguir a la persona.';
  if(E().modo === 'grabar') return 'Solo se puede cambiar con la silla quieta: termina el mapeado.';
  return '';
}
const seatPct = h => (h - S.seat.min) / (S.seat.max - S.seat.min) * 100;
function seatSub(){ const A = S.seat; return A.moving > 0 ? 'Subiendo…' : A.moving < 0 ? 'Bajando…' : A.h === A.mine ? 'Es tu altura guardada.' : A.h >= A.max ? 'Está en la más alta.' : A.h <= A.min ? 'Está en la más baja.' : `Tu altura guardada es ${A.mine} cm.`; }
function seatShow(){ const A = S.seat; if($('seat-h')){ $('seat-h').textContent = A.h; $('seat-fill').style.height = seatPct(A.h) + '%'; $('seat-sub').textContent = seatSub(); } }
function seatStep(d){ const A = S.seat; if(seatBlocked()) return false; const n = Math.max(A.min, Math.min(A.max, A.h + d)); if(n === A.h) return false; A.h = n; seatShow(); return true; }
let seatT = 0;
function seatStop(){ clearInterval(seatT); seatT = 0; S.seat.moving = 0; S.seat.target = null; document.querySelectorAll('.seat-btns .held').forEach(b => b.classList.remove('held')); seatShow(); }
function seatHold(d, btn, ev){
  if(seatBlocked()) return;
  seatStop(); S.seat.moving = d; btn.classList.add('held'); btn.setPointerCapture && ev && btn.setPointerCapture(ev.pointerId);
  const up = () => { seatStop(); btn.removeEventListener('pointerup', up); btn.removeEventListener('pointercancel', up); btn.removeEventListener('lostpointercapture', up); };
  btn.addEventListener('pointerup', up); btn.addEventListener('pointercancel', up); btn.addEventListener('lostpointercapture', up);
  seatStep(d); seatT = setInterval(() => { if(!seatStep(d)) seatStop(); }, 180);
}
function seatGo(h){
  if(seatBlocked()) return;
  seatStop(); const A = S.seat; A.target = h; A.moving = Math.sign(h - A.h); seatShow();
  if(!A.moving) return;
  seatT = setInterval(() => { if(A.h === A.target || !seatStep(A.moving)) seatStop(); }, 180);
}

function viewSeat(){
  const A = S.seat, why = seatBlocked();
  return `<span class="maqueta">Maqueta: aún no conectada a la silla</span><h2>Altura del asiento</h2><p class="mute" style="margin-bottom:18px">Sube o baja el asiento para llegar a una mesa o pasar a otra silla o a la cama.</p>
      <div class="seat"><div>
        <div class="lbl">Altura ahora</div>
        <div class="seat-now"><span id="seat-h">${A.h}</span><small>cm</small></div>
        <p class="mute" id="seat-sub">${seatSub()}</p>
        <div class="seat-btns">
          <button class="btn" ${why ? 'disabled' : ''} onpointerdown="seatHold(1, this, event)" onclick="if(event.detail===0) seatStep(1)">${ic('up')} Subir</button>
          <button class="btn" ${why ? 'disabled' : ''} onpointerdown="seatHold(-1, this, event)" onclick="if(event.detail===0) seatStep(-1)">${ic('down')} Bajar</button>
        </div>
        <div class="lbl" style="margin-bottom:8px">Ir directamente a</div>
        <div class="presets">
          <button class="btn" ${why ? 'disabled' : ''} onclick="seatGo(S.seat.mine)">Mi altura · ${A.mine} cm</button>
          <button class="btn" ${why ? 'disabled' : ''} onclick="seatGo(52)">Mesa · 52 cm</button>
          <button class="btn" ${why ? 'disabled' : ''} onclick="seatGo(S.seat.max)">Más alta · ${A.max} cm</button>
          <button class="btn" ${why ? 'disabled' : ''} onclick="seatGo(S.seat.min)">Más baja · ${A.min} cm</button>
        </div>
        <button class="btn ghost" style="margin-top:18px" onclick="S.seat.mine=S.seat.h;render();toast('Guardada: ${'${S.seat.h}'} cm es tu altura')">Guardar esta altura como la mía</button>
        ${why ? `<div class="seat-lock">${ic('lock')} ${why}</div>` : ''}
      </div>
      <div class="track" aria-hidden="true"><div class="ends"><span>${A.max} cm</span><span>${A.min} cm</span></div>
        <div class="rail"><div class="fill" id="seat-fill" style="height:${seatPct(A.h)}%"></div><div class="mine" style="bottom:${seatPct(A.mine)}%"></div></div></div>
      </div>`;
}

// ------------------------------------------------------------------ camera with person following (mock-up, local to the tablet)
/* ---------- cámara: detectar personas y seguir a una ---------- */
const COLS = ['#2F6FD0', '#D0782F', '#7A4FC2', '#2E9A62', '#C2416B', '#8A6D3B'];
function newPerson(lx, d){ const C = S.cam, id = C.nextId++; return {id, lx0:lx, lx, d0:d, d, ph:Math.random() * 6, col:COLS[(id - 1) % COLS.length], vis:true}; }
function camOn(){
  const C = S.cam; C.on = true; C.sel = null; C.follow = false; C.lost = false; C.nextId = 1; C.t = 0;
  C.people = [newPerson(-.7, 2.4), newPerson(1.0, 3.4), newPerson(-1.9, 4.6)];
  render(); camLoop();
}
function camOff(silent){ const C = S.cam; C.on = false; C.follow = false; C.sel = null; C.lost = false; C.leaving = false; cancelAnimationFrame(camRaf); if(!silent) render(); }
function camPick(id){ const C = S.cam; if(C.follow) return; C.sel = id; camSig = ''; drawCam(); }
function camFollow(){ const C = S.cam; if(viajeActivo()) return toast('Hay un viaje en marcha: cancélalo antes'); C.follow = true; C.lost = false; render(); }
function camUnfollow(){ const C = S.cam; C.follow = false; C.lost = false; C.leaving = false; C.finding = false; C.sel = null; render(); }
function camFind(){
  const C = S.cam; C.finding = true; camSig = ''; drawCam();
  setTimeout(() => { const p = C.people.find(q => q.id === C.sel); if(p){ p.vis = true; p.lx = .5; p.d = 2.6; } C.lost = false; C.finding = false; camSig = ''; drawCam(); }, 1800);
}
function simCamLost(){
  const C = S.cam;
  if(!C.follow || C.lost) return toast('Primero activa el seguimiento de una persona en la cámara');
  C.leaving = true;
}
let camRaf = 0, camSig = '';
function camLoop(){
  cancelAnimationFrame(camRaf); let lt = performance.now();
  const step = now => {
    const C = S.cam; if(!C.on) return;
    const dt = Math.min(.1, (now - lt) / 1000); lt = now; C.t += dt;
    const moving = C.follow && !C.lost && !parado();
    const v = SPEEDS[S.speed].v;
    for(const p of C.people){
      if(!p.vis) continue;
      if(C.follow && p.id === C.sel){
        if(C.leaving){ p.lx += 1.4 * dt; if(400 + 300 * p.lx / p.d > 880){ p.vis = false; C.leaving = false; C.lost = true; } }
        else if(!C.lost){ p.d = 1.6 + Math.sin(C.t * .8) * .22; p.lx = Math.sin(C.t * .5) * .35; }
      } else if(moving){
        p.d -= v * dt; if(p.d < .9) p.vis = false;
      } else if(!C.follow){
        p.lx = p.lx0 + Math.sin(C.t * .45 + p.ph) * .35; p.d = p.d0 + Math.sin(C.t * .3 + p.ph) * .3;
      }
    }
    if(moving){ C.scroll += v * dt; }
    if(!C.follow){
      C.spawn += dt;
      if(C.people.filter(p => p.vis).length < 3 && C.spawn > 3){ C.spawn = 0; const p = newPerson((Math.random() - .5) * 2.6, 6); p.d0 = 4 + Math.random(); C.people.push(p); }
    }
    C.people = C.people.filter(p => p.vis || p.id === C.sel);
    drawCam();
    camRaf = requestAnimationFrame(step);
  };
  camRaf = requestAnimationFrame(step);
}
const VPX = 400, VPY = 190, F = 300;
const projX = (lx, d) => VPX + F * lx / d, projY = (h, d) => VPY + F * (1 - h) / d;
function drawCam(){
  const C = S.cam, g = $('camscene'); if(!g || S.view !== 'cam') return;
  let h = `<rect width="800" height="500" fill="#E9EEF2"/>
    <polygon points="${projX(-1.6, 14)},${projY(2.6, 14)} ${projX(-1.6, 14)},${projY(0, 14)} ${projX(-1.6, .8)},${projY(0, .8)} ${projX(-1.6, .8)},${projY(2.6, .8)}" fill="#CBD5DD"/>
    <polygon points="${projX(1.6, 14)},${projY(2.6, 14)} ${projX(1.6, 14)},${projY(0, 14)} ${projX(1.6, .8)},${projY(0, .8)} ${projX(1.6, .8)},${projY(2.6, .8)}" fill="#C3CED7"/>
    <rect x="${projX(-1.6, 14)}" y="${projY(2.6, 14)}" width="${projX(1.6, 14) - projX(-1.6, 14)}" height="${projY(0, 14) - projY(2.6, 14)}" fill="#DCE3E9"/>
    <polygon points="${projX(-1.6, 14)},${projY(0, 14)} ${projX(1.6, 14)},${projY(0, 14)} ${projX(1.6, .8)},${projY(0, .8)} ${projX(-1.6, .8)},${projY(0, .8)}" fill="#A9B5BF"/>`;
  const frac = C.scroll % 1;
  for(let n = 1; n < 15; n++){ const z = n - frac; if(z < .8) continue; h += `<line x1="${projX(-1.6, z)}" y1="${projY(0, z)}" x2="${projX(1.6, z)}" y2="${projY(0, z)}" stroke="#97A4AF" stroke-width="${Math.min(3, 3 / z * 1.5)}"/>`; }
  const vis = C.people.filter(p => p.vis).sort((a, b) => b.d - a.d);
  for(const p of vis){
    const k = F / p.d, x = projX(p.lx, p.d), fy = projY(0, p.d), sw = Math.sin(C.t * 5 + p.ph) * .06 * k;
    const sel = p.id === C.sel, dim = C.follow && !sel;
    h += `<g opacity="${dim ? .45 : 1}">
      <rect x="${x - .13 * k + sw * .3}" y="${fy - .86 * k}" width="${.11 * k}" height="${.86 * k}" rx="${.04 * k}" fill="#2B3640"/>
      <rect x="${x + .02 * k - sw * .3}" y="${fy - .86 * k}" width="${.11 * k}" height="${.86 * k}" rx="${.04 * k}" fill="#36424D"/>
      <rect x="${x - .21 * k}" y="${fy - 1.45 * k}" width="${.42 * k}" height="${.66 * k}" rx="${.12 * k}" fill="${p.col}"/>
      <circle cx="${x}" cy="${fy - 1.6 * k}" r="${.12 * k}" fill="#E2B48F"/></g>`;
    const bx = x - .32 * k, by = fy - 1.8 * k, bw = .64 * k, bh = 1.84 * k, col = sel ? '#16DE66' : '#FFFFFF';
    const lbl = `Persona ${p.id}`, lw = 104;
    h += `<g onpointerdown="camPick(${p.id})" style="cursor:pointer" opacity="${dim ? .5 : 1}">
      <rect x="${bx}" y="${by}" width="${bw}" height="${bh}" rx="8" fill="rgba(255,255,255,.01)" stroke="${col}" stroke-width="${sel ? 5 : 3}"/>
      <rect x="${bx}" y="${by - 34}" width="${lw}" height="30" rx="7" fill="${sel ? '#16DE66' : 'rgba(0,25,92,.88)'}"/>
      <text x="${bx + 10}" y="${by - 13}" fill="${sel ? '#00195C' : '#fff'}" font-size="16" font-weight="600" font-family="Instrument Sans, sans-serif">${lbl}</text>
      <text x="${bx + 4}" y="${by + bh + 22}" fill="${sel ? '#00195C' : '#0B1633'}" font-size="15" font-weight="600" style="paint-order:stroke;stroke:#fff;stroke-width:4px">${p.d.toFixed(1).replace('.', ',')} m</text></g>`;
  }
  g.innerHTML = h;
  const msg = $('cammsg');
  if(msg) msg.textContent = parado() ? 'Parada con el botón PARAR' : C.follow ? (C.lost ? (C.finding ? 'Buscando a la persona…' : `He perdido a Persona ${C.sel}. Me he parado.`) : `Siguiendo a Persona ${C.sel}`) : C.sel ? `Persona ${C.sel} elegida` : 'Toca a una persona para elegirla';
  const sig = JSON.stringify([C.follow, C.lost, C.finding, C.sel, C.people.filter(p => p.vis).map(p => p.id), S.speed]);
  if(sig !== camSig && $('camside')){ camSig = sig; $('camside').innerHTML = camSide(); }
  for(const p of vis){ const e = $('cd-' + p.id); if(e) e.textContent = p.d.toFixed(1).replace('.', ',') + ' m'; }
  const f = $('cd-f'), sp = C.people.find(p => p.id === C.sel); if(f && sp) f.textContent = sp.d.toFixed(1).replace('.', ',') + ' m';
}
function camSide(){
  const C = S.cam;
  if(!C.on) return `<span class="maqueta">Maqueta: aún no conectada a la silla</span><h3>Seguir a una persona</h3><p class="mute" style="font-size:16px">Enciende la cámara: reconocerá a las personas que tengas delante y podrás pedir a la silla que siga a una.</p>`;
  if(C.follow){
    if(C.lost) return `<span class="up" style="color:var(--bad)">Seguimiento en pausa</span><h2 style="font-size:26px;margin:0">He perdido a Persona ${C.sel}</h2>
      <p class="mute" style="font-size:16px">Me he parado. Si vuelvo a verla, sigo.</p>
      <button class="btn pri" ${C.finding ? 'disabled' : ''} onclick="camFind()">${C.finding ? 'Buscando…' : 'Buscar de nuevo'}</button>
      <button class="btn ghost" onclick="camUnfollow()">Dejar de seguir</button>`;
    return `<span class="up mute">Siguiendo a</span><h2 style="font-size:32px;margin:0">Persona ${C.sel}</h2>
      <div><div class="stat"><span>Distancia</span><b id="cd-f">–</b></div><div class="stat"><span>Me quedo a</span><b>1,5 m detrás</b></div><div class="stat"><span>Velocidad máxima</span><b>${SPEEDS[S.speed].v.toLocaleString('es-ES')} m/s</b></div></div>
      <p class="mute" style="font-size:15px">Si la pierdo de vista o alguien se cruza, me paro.</p>
      <button class="btn danger huge" style="margin-top:auto" onclick="camUnfollow()">Dejar de seguir</button>`;
  }
  const vis = C.people.filter(p => p.vis);
  const selOk = C.sel && vis.find(p => p.id === C.sel);
  return `<h3>Personas delante: ${vis.length}</h3><p class="mute" style="font-size:15px">Toca a una persona en la imagen o en la lista.</p>
    <div class="plist">${vis.map(p => `<button class="prow ${p.id === C.sel ? 'on' : ''}" onclick="camPick(${p.id})"><i style="background:${p.col}"></i>Persona ${p.id}<b id="cd-${p.id}"></b></button>`).join('')}</div>
    ${selOk ? `<button class="btn pri huge" style="margin-top:auto" onclick="camFollow()">Activar seguimiento</button>` : '<div style="margin-top:auto"></div>'}
    <button class="btn ghost" onclick="camOff()">Apagar cámara</button>`;
}
function viewCam(){
  const C = S.cam;
  if(!C.on) return `<div class="cam"><div class="feed off"><div style="text-align:center;color:#AEBAC4">${ic('camera', 'i camico')}
      <h2 style="margin:14px 0 6px">Cámara apagada</h2><p style="font-size:17px">La silla mira hacia delante con su cámara.</p>
      <button class="btn pri huge" style="margin-top:22px" onclick="camOn()">Encender cámara</button></div></div>
    <div class="recside">${camSide()}</div></div>`;
  return `<div class="cam"><div class="feed"><svg class="camsvg" viewBox="0 0 800 500" preserveAspectRatio="xMidYMid slice"><g id="camscene"></g></svg>
      <div class="live"><span class="recdot"></span>En directo</div><div id="cammsg" class="cammsg"></div></div>
    <div id="camside" class="recside"></div></div>`;
}


// ------------------------------------------------------------------ start
fetch('iqs-logo.svg').then(r => r.text()).then(s => { LOGO = s; render(); }).catch(() => {});
Robot.conectar(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
render();
