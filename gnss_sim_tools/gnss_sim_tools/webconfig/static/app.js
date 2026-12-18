/* gnss_sim web configurator: form <-> server previews. No framework; the server computes everything. */
'use strict';

const S = {
  schema: [], base: null, form: {}, scenes: [], configs: [], stations: null, saveDir: '',
  sceneMeta: null, sceneImg: null, view: null, place: 'rover',
  cov: null, covImg: null, resolvedBase: null, baseline: null, cercana: null,
  seq: 0, timer: null, regional: false, map: null, mapState: 'none', lastBaseKey: '',
};
const $ = (id) => document.getElementById(id);
const el = (tag, attrs = {}, ...kids) => {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === 'class') e.className = v;
    else if (k === 'text') e.textContent = v;
    else if (k.startsWith('on')) e.addEventListener(k.slice(2), v);
    else if (v !== null && v !== undefined && v !== false) e.setAttribute(k, v === true ? '' : v);
  }
  for (const k of kids) if (k !== null && k !== undefined) e.append(k);
  return e;
};
const SVGNS = 'http://www.w3.org/2000/svg';
const svg = (tag, attrs = {}, ...kids) => {
  const e = document.createElementNS(SVGNS, tag);
  for (const [k, v] of Object.entries(attrs)) if (v !== null && v !== undefined) e.setAttribute(k, v);
  for (const k of kids) if (k !== null && k !== undefined) e.append(k);
  return e;
};
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const fmt = (v, nd = 1, unit = '') => (v === null || v === undefined || Number.isNaN(v)) ? '–'
  : Number(v).toLocaleString('es-ES', { minimumFractionDigits: nd, maximumFractionDigits: nd }) + (unit ? ' ' + unit : '');

/* Promises without async/await: the file stays within ES2016 syntax so that it can be checked with Qt's JavaScript
   engine where no browser or node is available (gnss_sim_tools/tests/js). */
function getJson(url) { return fetch(url).then((r) => r.json()); }
function post(url, extra = {}) {
  return fetch(url, { method: 'POST', headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(Object.assign({ base: S.base, form: S.form }, extra)) })
    .then((r) => { if (!r.ok) throw new Error('HTTP ' + r.status); return r.json(); });
}
function note(text, level = 'info') { return el('p', { class: 'note ' + (level === 'info' ? '' : level), text }); }
function banner(text) { const b = $('banner'); b.hidden = !text; b.textContent = text || ''; }

/* ------------------------------------------------------------------ tooltip */
function tipShow(ev, html) {
  const t = $('tip'); t.innerHTML = html; t.hidden = false;
  const x = Math.min(ev.clientX + 14, window.innerWidth - t.offsetWidth - 8);
  const y = Math.min(ev.clientY + 14, window.innerHeight - t.offsetHeight - 8);
  t.style.left = x + 'px'; t.style.top = y + 'px';
}
function tipHide() { $('tip').hidden = true; }

/* ------------------------------------------------------------------ form */
function visible(f) {
  if (!f.show_if) return true;
  return Object.entries(f.show_if).every(([k, vals]) => vals.includes(S.form[k]));
}
function setValue(key, value, opts = {}) {
  S.form[key] = value;
  updateVisibility();
  if (key === 'session.scene') loadScene();
  if (key === 'corrections.source') {
    if (value === 'radio' && !S.form['corrections.base.world_xy']) S.place = 'base';
    syncPlaceButtons(); renderBaseBox();
  }
  if (key === 'session.start_utc') renderDateInfo();
  if (!opts.quiet) schedule();
}
function control(f) {
  const id = 'f_' + f.key.replace(/\W/g, '_');
  const v = S.form[f.key];
  let c;
  if (f.type === 'select') {
    c = el('select', { id, onchange: (e) => setValue(f.key, e.target.value) },
      ...f.options.map(([val, lab]) => el('option', { value: val, text: lab, selected: val === v })));
  } else if (f.type === 'bool') {
    c = el('input', { id, type: 'checkbox', checked: !!v, onchange: (e) => setValue(f.key, e.target.checked) });
  } else if (f.type === 'multi') {
    c = el('div', { class: 'multi', id, role: 'group' }, ...f.options.map(([val, lab]) =>
      el('label', { class: 'chk' }, el('input', { type: 'checkbox', checked: (v || []).includes(val), onchange: (e) => {
        const cur = new Set(S.form[f.key] || []);
        if (e.target.checked) cur.add(val); else cur.delete(val);
        setValue(f.key, f.options.map((o) => o[0]).filter((o) => cur.has(o)));
      } }), lab)));
  } else if (f.type === 'scene') {
    c = el('select', { id, onchange: (e) => setValue(f.key, e.target.value) },
      ...S.scenes.map((s) => el('option', { value: s.path, text: s.name, selected: s.path === v })));
  } else if (f.type === 'datetime') {
    const iso = (v || '').replace('Z', '');
    const d = el('input', { id, type: 'date', value: iso.slice(0, 10), 'aria-label': 'Fecha (UTC)' });
    const t = el('input', { id: id + '_t', type: 'time', value: iso.slice(11, 16) || '12:00', 'aria-label': 'Hora (UTC)' });
    const upd = () => { if (d.value && t.value) setValue(f.key, d.value + 'T' + t.value + ':00Z'); };
    d.addEventListener('change', upd); t.addEventListener('change', upd);
    const now = el('button', { type: 'button', text: 'Ahora', onclick: () => {
      const n = new Date(); n.setUTCSeconds(0, 0);
      const s = n.toISOString(); d.value = s.slice(0, 10); t.value = s.slice(11, 16); upd();
    } });
    c = el('div', { class: 'inline' }, d, t, el('span', { class: 'unit', text: 'UTC' }), now);
  } else if (f.type === 'text') {
    c = el('input', { id, type: 'text', value: v ?? '', spellcheck: 'false', onchange: (e) => setValue(f.key, e.target.value) });
  } else {
    const isInt = f.type === 'int' || f.type === 'int_or_null';
    c = el('input', { id, type: 'number', value: v ?? '', step: f.step ?? (isInt ? 1 : 'any'), min: f.min, max: f.max,
      placeholder: f.type === 'int_or_null' ? 'semilla global' : null,
      onchange: (e) => {
        const raw = e.target.value;
        if (raw === '') { if (f.type === 'int_or_null') setValue(f.key, null); else e.target.value = S.form[f.key]; return; }
        setValue(f.key, isInt ? parseInt(raw, 10) : parseFloat(raw));
      } });
  }
  const wide = f.type === 'datetime' || f.type === 'multi' || f.type === 'scene' ||
    (f.type === 'select' && f.options.some((o) => o[1].length > 26));
  const row = el('div', { class: 'field' + (wide ? ' wide' : ''), 'data-key': f.key },
    el('label', { class: 'name', for: id }, f.label, f.assumption ? ' ' : null,
      f.assumption ? el('span', { class: 'badge', text: 'SUPUESTO', title: 'Valor supuesto: no medido ni calibrado' }) : null),
    el('div', { class: 'ctl' }, c, f.unit && f.type !== 'datetime' ? el('span', { class: 'unit', text: f.unit }) : null));
  if (f.help) row.append(el('p', { class: 'help', text: f.help }));
  return row;
}
function renderForm() {
  const form = $('form'); form.replaceChildren();
  const open = { session: true, scene: true, atmosphere: true, receiver: false, rtk: true };
  for (const g of S.schema) {
    const body = el('div', { class: 'gbody' });
    const adv = el('details', { class: 'adv' }, el('summary', { text: 'Avanzado' }));
    for (const f of g.fields) {
      (f.advanced ? adv : body).append(control(f));
      if (f.key === 'session.start_utc') body.append(el('div', { id: 'dateInfo' }));
      if (f.key === 'atmosphere.troposphere.source') body.append(el('div', { id: 'weatherInfo' }));
      if (f.key === 'corrections.source') body.append(el('div', { id: 'baseBox' }));
    }
    if (adv.children.length > 1) body.append(adv);
    form.append(el('details', { class: 'group', open: open[g.id] }, el('summary', { text: g.title }), body));
  }
  form.addEventListener('submit', (e) => e.preventDefault());
  updateVisibility(); renderDateInfo(); renderBaseBox(); syncPlaceButtons();
}
function updateVisibility() {
  const all = Object.fromEntries(S.schema.flatMap((g) => g.fields).map((f) => [f.key, f]));
  document.querySelectorAll('.field[data-key]').forEach((row) => { row.hidden = !visible(all[row.dataset.key]); });
  document.querySelectorAll('details.adv').forEach((d) => {
    d.hidden = ![...d.querySelectorAll('.field')].some((r) => !r.hidden);
  });
}
function renderDateInfo() {
  const box = $('dateInfo'); if (!box) return;
  box.replaceChildren();
  const iso = S.form['session.start_utc'];
  const d = new Date(iso);
  if (Number.isNaN(d.getTime())) { box.append(note('Fecha no válida.', 'err')); return; }
  const local = d.toLocaleString('es-ES', { timeZone: 'Europe/Madrid', dateStyle: 'full', timeStyle: 'short' });
  box.append(el('p', { class: 'help', text: 'Hora local de Madrid: ' + local }));
  if (d.getTime() > Date.now()) {
    box.append(note('La fecha está en el futuro: las efemérides se extrapolan (se repiten las órbitas del último día ' +
      'disponible) y no hay meteorología real más allá de la predicción.', 'warn'));
  }
}

/* ------------------------------------------------------------------ base station placement */
function stationLabel(s) { return s.station + ' · ' + s.name + (s.network !== S.stations.ign_network ? ' (' + s.network + ')' : ''); }
function renderBaseBox() {
  const box = $('baseBox'); if (!box) return;
  box.replaceChildren();
  const src = S.form['corrections.source'];
  if (src === 'off') return;
  const sub = el('div', { class: 'subbox' });
  if (src === 'radio') {
    const xy = S.form['corrections.base.world_xy'];
    sub.append(el('h3', { text: 'Posición de la base dentro del mundo' }),
      el('p', { class: 'help', text: 'Pulse «Clic: base» sobre la vista de la escena y marque el punto, o escriba las ' +
        'coordenadas del frame de la escena (ENU, metros).' }));
    const mk = (i, lab) => el('label', { class: 'inline' }, lab, el('input', { type: 'number', step: '0.5', value: xy ? xy[i] : '',
      style: 'width:7em', onchange: (e) => {
        const cur = (S.form['corrections.base.world_xy'] || [0, 0]).slice(); cur[i] = parseFloat(e.target.value) || 0;
        setValue('corrections.base.world_xy', cur); drawScene();
      } }), el('span', { class: 'unit', text: 'm' }));
    sub.append(el('div', { class: 'inline' }, mk(0, 'x (este)'), mk(1, 'y (norte)')));
    if (!xy) sub.append(note('Falta marcar la posición de la base.', 'warn'));
    if (S.resolvedBase && xy) {
      sub.append(el('p', { class: 'help', text: 'Pie del mástil: ' + S.resolvedBase.lat.toFixed(6) + '°, ' +
        S.resolvedBase.lon.toFixed(6) + '°, h ' + S.resolvedBase.h.toFixed(2) + ' m (suelo del modelo).' }));
    }
  } else {
    const place = S.form['corrections.base.placement'] || 'cercana3';
    const st = S.stations.stations || [];
    const radio = (val, labelNodes) => el('label', { class: 'radio' }, el('input', { type: 'radio', name: 'placement',
      value: val, checked: place === val, onchange: () => { setValue('corrections.base.placement', val); renderBaseBox(); } }),
      ' ', ...labelNodes);
    sub.append(el('h3', { text: 'Posición de la estación base (NTRIP)' }));
    const near = S.cercana && S.cercana.station
      ? S.cercana.station.station + ' · ' + S.cercana.station.name + ' a ' + fmt(S.cercana.distance_km, 1, 'km') : '…';
    sub.append(radio('cercana3', [el('strong', { text: 'CERCANA3' }), ' — estación ERGNSS más cercana al origen de la escena: ' + near]));
    sub.append(radio('ign_station', ['Una estación de la lista del IGN']));
    if (place === 'ign_station') {
      const list = st.filter((s) => S.regional || s.network === S.stations.ign_network)
        .slice().sort((a, b) => a.name.localeCompare(b.name, 'es'));
      const cur = S.form['corrections.base.station'];
      sub.append(el('div', { class: 'inline' },
        el('select', { 'aria-label': 'Estación', style: 'max-width:100%', onchange: (e) => setValue('corrections.base.station', e.target.value) },
          el('option', { value: '', text: '— elija una estación —', selected: !cur }),
          ...list.map((s) => el('option', { value: s.mountpoint, text: s.name + ' — ' + s.station + (s.network !== S.stations.ign_network ? ' (' + s.network + ')' : ''), selected: s.mountpoint === cur }))),
        el('label', { class: 'chk' }, el('input', { type: 'checkbox', checked: S.regional, onchange: (e) => { S.regional = e.target.checked; renderBaseBox(); drawMap(); } }),
          'incluir redes autonómicas')));
    }
    sub.append(radio('custom', ['Otro país / personalizada: coordenadas a mano o clic en el mapa']));
    if (place === 'custom') {
      const mk = (k, lab, step, unit) => el('label', { class: 'inline' }, lab, el('input', { type: 'number', step, style: 'width:8.5em',
        value: S.form['corrections.base.' + k] ?? '', onchange: (e) => setValue('corrections.base.' + k, parseFloat(e.target.value)) }),
        el('span', { class: 'unit', text: unit }));
      sub.append(el('div', { class: 'inline' }, mk('lat', 'lat', '0.0001', '°'), mk('lon', 'lon', '0.0001', '°'), mk('h', 'h', '1', 'm')));
    }
    const n = st.filter((s) => s.network === S.stations.ign_network).length;
    sub.append(el('p', { class: 'help', text: st.length
      ? 'Lista: ' + S.stations.source + ', descargada el ' + (S.stations.retrieved_utc || '').slice(0, 10) + ' (' + n +
        ' estaciones ERGNSS, ' + st.length + ' con las redes autonómicas). Coordenadas redondeadas a 0,01° (~1 km) y sin ' +
        'altura en la fuente: se usa la altura del origen de la escena.'
      : 'No hay lista de estaciones (' + (S.stations.note || '') + '): use coordenadas manuales.' }));
  }
  box.append(sub);
}
function syncPlaceButtons() {
  const radio = S.form['corrections.source'] === 'radio';
  $('placeBase').disabled = !radio;
  if (!radio && S.place === 'base') S.place = 'rover';
  $('placeRover').classList.toggle('on', S.place === 'rover');
  $('placeBase').classList.toggle('on', S.place === 'base');
  $('covToggleWrap').hidden = !radio;
}

/* ------------------------------------------------------------------ scene canvas */
const cv = () => $('sceneCanvas');
function fitScene() {
  if (!S.sceneMeta) return;
  const c = cv();
  let [x0, x1, y0, y1] = S.sceneMeta.ground_extent;
  const pts = [S.form['session.rover_xy'], S.form['corrections.source'] === 'radio' ? S.form['corrections.base.world_xy'] : null];
  for (const p of pts) if (p) { x0 = Math.min(x0, p[0] - 10); x1 = Math.max(x1, p[0] + 10); y0 = Math.min(y0, p[1] - 10); y1 = Math.max(y1, p[1] + 10); }
  const s = Math.min(c.width / (x1 - x0), c.height / (y1 - y0)) * 0.94;
  S.view = { s, cx: (x0 + x1) / 2, cy: (y0 + y1) / 2 };
  drawScene();
}
const w2c = (x, y) => { const c = cv(); return [c.width / 2 + (x - S.view.cx) * S.view.s, c.height / 2 - (y - S.view.cy) * S.view.s]; };
const c2w = (X, Y) => { const c = cv(); return [S.view.cx + (X - c.width / 2) / S.view.s, S.view.cy - (Y - c.height / 2) / S.view.s]; };
function resizeCanvas() {
  const c = cv();
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = Math.max(320, Math.round(c.clientWidth * dpr));
  const h = Math.round(w * 0.6);
  if (c.width !== w || c.height !== h) {
    const old = S.view ? S.view.s / c.width : null;
    c.width = w; c.height = h;
    if (S.view && old) S.view.s = old * w;
  }
}
function drawImageExtent(ctx, img, ext) {
  const [X0, Y0] = w2c(ext[0], ext[3]);
  const [X1, Y1] = w2c(ext[1], ext[2]);
  ctx.drawImage(img, X0, Y0, X1 - X0, Y1 - Y0);
}
function drawScene() {
  const c = cv(); const ctx = c.getContext('2d');
  const k = c.width / Math.max(1, c.clientWidth);
  ctx.clearRect(0, 0, c.width, c.height);
  ctx.fillStyle = css('--surface-2'); ctx.fillRect(0, 0, c.width, c.height);
  if (!S.view || !S.sceneImg) { ctx.fillStyle = css('--muted'); ctx.font = `${13 * k}px system-ui`; ctx.fillText('Cargando la escena…', 14 * k, 24 * k); return; }
  ctx.imageSmoothingEnabled = true;
  drawImageExtent(ctx, S.sceneImg, S.sceneMeta.extent);
  const radio = S.form['corrections.source'] === 'radio';
  if (radio && S.covImg && $('covToggle').checked) { ctx.imageSmoothingEnabled = false; drawImageExtent(ctx, S.covImg, S.cov.extent); ctx.imageSmoothingEnabled = true; }
  const ink = '#0b0b0b', paper = '#ffffff';
  const label = (X, Y, text) => {
    ctx.font = `600 ${12 * k}px system-ui`; const w = ctx.measureText(text).width;
    ctx.fillStyle = 'rgba(255,255,255,.88)'; ctx.fillRect(X + 9 * k, Y - 9 * k, w + 8 * k, 17 * k);
    ctx.fillStyle = ink; ctx.fillText(text, X + 13 * k, Y + 4 * k);
  };
  const rover = S.form['session.rover_xy'], base = S.form['corrections.base.world_xy'];
  if (radio && base && rover) {
    const [a, b] = w2c(...base), [p, q] = w2c(...rover);
    ctx.setLineDash([6 * k, 5 * k]); ctx.strokeStyle = ink; ctx.lineWidth = 1.2 * k;
    ctx.beginPath(); ctx.moveTo(a, b); ctx.lineTo(p, q); ctx.stroke(); ctx.setLineDash([]);
  }
  if (radio && base) {
    const [X, Y] = w2c(...base); const r = 9 * k;
    ctx.beginPath(); ctx.moveTo(X, Y - r); ctx.lineTo(X + r * 0.9, Y + r * 0.7); ctx.lineTo(X - r * 0.9, Y + r * 0.7); ctx.closePath();
    ctx.fillStyle = '#eb6834'; ctx.fill(); ctx.lineWidth = 2 * k; ctx.strokeStyle = paper; ctx.stroke();
    label(X, Y, 'base');
  }
  if (rover) {
    const [X, Y] = w2c(...rover);
    ctx.beginPath(); ctx.arc(X, Y, 7 * k, 0, 2 * Math.PI); ctx.fillStyle = '#2a78d6'; ctx.fill();
    ctx.lineWidth = 2 * k; ctx.strokeStyle = paper; ctx.stroke();
    label(X, Y, 'rover');
  }
  // scale bar and north
  const target = 110 * k / S.view.s; const pow = Math.pow(10, Math.floor(Math.log10(target)));
  const len = [1, 2, 5, 10].map((m) => m * pow).filter((m) => m <= target).pop() || pow;
  const bx = c.width - 16 * k - len * S.view.s, by = c.height - 16 * k;
  ctx.fillStyle = 'rgba(255,255,255,.88)'; ctx.fillRect(bx - 8 * k, by - 22 * k, len * S.view.s + 16 * k, 30 * k);
  ctx.strokeStyle = ink; ctx.lineWidth = 2 * k; ctx.beginPath(); ctx.moveTo(bx, by); ctx.lineTo(bx + len * S.view.s, by); ctx.stroke();
  ctx.fillStyle = ink; ctx.font = `${11 * k}px system-ui`; ctx.fillText(len + ' m', bx, by - 7 * k);
  ctx.fillStyle = 'rgba(255,255,255,.88)'; ctx.fillRect(10 * k, 10 * k, 30 * k, 22 * k);
  ctx.fillStyle = ink; ctx.font = `600 ${12 * k}px system-ui`; ctx.fillText('N ↑', 15 * k, 26 * k);
}
function initCanvas() {
  const c = cv(); let drag = null;
  const pos = (e) => { const r = c.getBoundingClientRect(); const k = c.width / r.width; return [(e.clientX - r.left) * k, (e.clientY - r.top) * k]; };
  c.addEventListener('pointerdown', (e) => { if (!S.view) return; c.setPointerCapture(e.pointerId); drag = { p: pos(e), v: Object.assign({}, S.view), moved: false }; });
  c.addEventListener('pointermove', (e) => {
    if (!S.view) return;
    const p = pos(e);
    if (drag) {
      if (Math.hypot(p[0] - drag.p[0], p[1] - drag.p[1]) > 5) drag.moved = true;
      if (drag.moved) { S.view.cx = drag.v.cx - (p[0] - drag.p[0]) / S.view.s; S.view.cy = drag.v.cy + (p[1] - drag.p[1]) / S.view.s; drawScene(); }
    }
    const [x, y] = c2w(...p);
    $('sceneInfo').textContent = `x ${x.toFixed(1)} m, y ${y.toFixed(1)} m (frame de la escena). Rueda: ampliar. Arrastrar: mover. Clic: colocar ` +
      (S.place === 'base' ? 'la base.' : 'el rover.');
  });
  c.addEventListener('pointerup', (e) => {
    if (!drag) return;
    const moved = drag.moved; drag = null;
    if (moved) return;
    const [x, y] = c2w(...pos(e));
    placeAt(Math.round(x * 10) / 10, Math.round(y * 10) / 10);
  });
  c.addEventListener('wheel', (e) => {
    if (!S.view) return; e.preventDefault();
    const p = pos(e); const [x, y] = c2w(...p);
    const f = Math.exp(-e.deltaY * 0.0015);
    S.view.s = Math.min(60 * (c.width / 900), Math.max(0.3 * (c.width / 900), S.view.s * f));
    S.view.cx = x - (p[0] - c.width / 2) / S.view.s; S.view.cy = y + (p[1] - c.height / 2) / S.view.s;
    drawScene();
  }, { passive: false });
  c.addEventListener('keydown', (e) => {
    if (!S.view) return;
    const step = 40 / S.view.s * (c.width / 900);
    const acts = { '+': () => { S.view.s *= 1.25; }, '-': () => { S.view.s /= 1.25; }, ArrowLeft: () => { S.view.cx -= step; }, ArrowRight: () => { S.view.cx += step; }, ArrowUp: () => { S.view.cy += step; }, ArrowDown: () => { S.view.cy -= step; } };
    if (acts[e.key]) { acts[e.key](); e.preventDefault(); drawScene(); }
  });
  $('placeRover').addEventListener('click', () => { S.place = 'rover'; syncPlaceButtons(); });
  $('placeBase').addEventListener('click', () => { S.place = 'base'; syncPlaceButtons(); });
  $('covToggle').addEventListener('change', () => { $('covLegend').hidden = !($('covToggle').checked && S.cov); drawScene(); });
  $('fitScene').addEventListener('click', fitScene);
  window.addEventListener('resize', () => { resizeCanvas(); drawScene(); });
}
function placeAt(x, y) {
  if (S.place === 'base' && S.form['corrections.source'] === 'radio') { setValue('corrections.base.world_xy', [x, y]); renderBaseBox(); } else setValue('session.rover_xy', [x, y]);
  drawScene();
}
function loadScene() {
  const path = S.form['session.scene'];
  S.sceneImg = null; S.sceneMeta = null; S.covImg = null; S.cov = null; drawScene();
  if (!path) return Promise.resolve();
  return getJson('/api/scene?path=' + encodeURIComponent(path)).then((meta) => {
    if (meta.error) { banner(meta.error); return; }
    const img = new Image();
    img.onload = () => { if (S.form['session.scene'] !== path) return; S.sceneMeta = meta; S.sceneImg = img; resizeCanvas(); fitScene(); };
    img.src = '/api/scene/topview.png?path=' + encodeURIComponent(path);
  }).catch((e) => banner('No se pudo cargar la escena (' + e.message + ').'));
}

/* ------------------------------------------------------------------ sky plot */
const PATH_ES = { 'LOS': 'visión directa', 'LOS+multipath': 'directa con multipath', 'NLOS': 'solo reflejada (NLOS)', 'penetrated': 'a través de muros o techo', 'lost': 'perdida' };
const STATE_ES = { los: 'cielo libre', blocked: 'tapado por la escena', foliage: 'tras follaje', below: 'bajo el horizonte de cálculo' };
function satClass(s) {
  if (!s.tracked) return 'lost';
  return s.state === 'blocked' ? 'obst' : 'clear';
}
function mark(cls, used, x, y, r = 6) {
  const blue = css('--series-1'), orange = css('--series-2'), grey = css('--neutral-mark'), surf = css('--surface');
  if (cls === 'lost') {
    return svg('path', { d: `M${x - 4},${y - 4}L${x + 4},${y + 4}M${x - 4},${y + 4}L${x + 4},${y - 4}`, stroke: grey, 'stroke-width': 2, 'stroke-linecap': 'round', fill: 'none' });
  }
  const col = cls === 'clear' ? blue : orange;
  const a = { fill: used ? col : surf, stroke: used ? surf : col, 'stroke-width': 2 };
  if (cls === 'clear') return svg('circle', Object.assign({ cx: x, cy: y, r }, a));
  return svg('path', Object.assign({ d: `M${x},${y - r - 1}L${x + r + 1},${y}L${x},${y + r + 1}L${x - r - 1},${y}Z` }, a));
}
function renderSky(d) {
  const W = 380, cx = W / 2, cy = W / 2, R = 158;
  const g = svg('svg', { viewBox: `0 0 ${W} ${W}`, role: 'img', 'aria-label': 'Diagrama del cielo: posición de los satélites' });
  const line = css('--line'), t2 = css('--text-2'), text = css('--text');
  for (const e of [0, 30, 60]) {
    g.append(svg('circle', { cx, cy, r: R * (90 - e) / 90, fill: e === 0 ? css('--surface-2') : 'none', stroke: line, 'stroke-width': 1 }));
    if (e) { const t = svg('text', { x: cx + 3, y: cy - R * (90 - e) / 90 + 12, 'font-size': 10, fill: t2 }); t.textContent = e + '°'; g.append(t); }
  }
  for (let a = 0; a < 360; a += 45) {
    const r = a * Math.PI / 180;
    g.append(svg('line', { x1: cx, y1: cy, x2: cx + R * Math.sin(r), y2: cy - R * Math.cos(r), stroke: line, 'stroke-width': 1 }));
  }
  for (const [lab, a] of [['N', 0], ['E', 90], ['S', 180], ['O', 270]]) {
    const r = a * Math.PI / 180;
    const t = svg('text', { x: cx + (R + 13) * Math.sin(r), y: cy - (R + 13) * Math.cos(r) + 4, 'font-size': 12, 'font-weight': 600, 'text-anchor': 'middle', fill: t2 });
    t.textContent = lab; g.append(t);
  }
  g.append(svg('circle', { cx, cy, r: R * (90 - d.mask_deg) / 90, fill: 'none', stroke: t2, 'stroke-width': 1, 'stroke-dasharray': '4 4' }));
  const order = { lost: 0, obst: 1, clear: 2 };
  const sats = d.sats.slice().sort((a, b) => order[satClass(a)] - order[satClass(b)]);
  const placed = [];
  for (const s of sats) {
    const r = R * (90 - s.el) / 90, a = s.az * Math.PI / 180;
    const x = cx + r * Math.sin(a), y = cy - r * Math.cos(a);
    const m = mark(satClass(s), s.used, x, y);
    // label on the right, or on the left / below when another satellite is close on that side
    const near = (dx, dy) => placed.some((q) => Math.abs(q[0] - (x + dx)) < 26 && Math.abs(q[1] - (y + dy)) < 10);
    const side = !near(20, 0) ? [9, 4, 'start'] : (!near(-20, 0) ? [-9, 4, 'end'] : [0, 17, 'middle']);
    placed.push([x, y], [x + (side[2] === 'start' ? 20 : (side[2] === 'end' ? -20 : 0)), y + (side[2] === 'middle' ? 14 : 0)]);
    const lab = svg('text', { x: x + side[0], y: y + side[1], 'font-size': 10, 'text-anchor': side[2], fill: text }); lab.textContent = s.prn;
    const hit = svg('circle', { cx: x, cy: y, r: 13, fill: 'transparent' });
    const html = `<strong>${s.prn}</strong><br>azimut ${fmt(s.az, 0)}°, elevación ${fmt(s.el, 0)}°<br>${STATE_ES[s.state]}; ${PATH_ES[s.path] || s.path}` +
      `<br>${s.tracked ? 'C/N0 ' + fmt(s.cn0, 0) + ' dB-Hz' : 'no seguido'}${s.used ? '; usado en la solución' : (s.tracked ? '; no usado' : '')}`;
    hit.addEventListener('mousemove', (e) => tipShow(e, html)); hit.addEventListener('mouseleave', tipHide);
    g.append(m, lab, hit);
  }
  $('skyPlot').replaceChildren(g);
  const st = d.stats;
  const tile = (v, l) => el('div', { class: 'tile' }, el('div', { class: 'v', text: v }), el('div', { class: 'l', text: l }));
  $('skyStats').replaceChildren(
    tile(String(st.n_above), 'sobre el horizonte'), tile(String(st.n_blocked), 'tapados por la escena'),
    tile(String(st.n_tracked), 'seguidos'), tile(String(st.n_used), 'usados en la solución'),
    tile(fmt(st.hdop, 2), 'HDOP'), tile(st.fix ? fmt(st.sigma_h_m, 2, 'm') : 'sin solución', 'error horizontal esperado (1σ)'));
  const lg = (cls, used, textv) => { const s = svg('svg', { width: 16, height: 16, viewBox: '0 0 16 16' }); s.append(mark(cls, used, 8, 8, 5)); return el('span', {}, s, textv); };
  $('skyLegend').replaceChildren(lg('clear', true, 'cielo libre, usado'), lg('clear', false, 'cielo libre, no usado'),
    lg('obst', true, 'tapado pero recibido, usado'), lg('obst', false, 'tapado pero recibido, no usado'), lg('lost', false, 'no seguido'));
  const rv = d.rover;
  $('skyHint').textContent = `Rover en x ${fmt(rv.enu[0], 1)}, y ${fmt(rv.enu[1], 1)}, antena a z ${fmt(rv.enu[2], 2)} m` +
    (rv.roofed ? ' — bajo techo.' : ' — a cielo abierto.') + ` Círculo discontinuo: máscara de ${fmt(d.mask_deg, 0)}°.` +
    (st.fix ? ` En este sorteo: error ${fmt(st.error_h_m, 2)} m; el receptor declararía ${fmt(st.reported_h_m, 2)} m.` : '') +
    (d.met ? ` Atmósfera usada: ${fmt(d.met.pressure_hpa, 0)} hPa, ${fmt(d.met.temperature_c, 1)} °C, humedad ${fmt(d.met.rel_humidity * 100, 0)} %.` : '');
  $('skyTime').textContent = d.time_utc.replace('T', ' ').replace('Z', ' UTC');
  const notes = $('notes'); notes.replaceChildren(...d.notes.map((n) => note(n.text, n.level)));
  const rows = d.sats.slice().sort((a, b) => a.prn.localeCompare(b.prn));
  $('skyTable').replaceChildren(el('div', { class: 'scroll' }, el('table', {},
    el('thead', {}, el('tr', {}, ...['Satélite', 'Azimut', 'Elevación', 'Geometría', 'Señal', 'C/N0', 'Usado'].map((h, i) => el('th', { text: h, class: [1, 2, 5].includes(i) ? 'num' : null })))),
    el('tbody', {}, ...rows.map((s) => el('tr', {}, el('td', { text: s.prn }), el('td', { class: 'num', text: fmt(s.az, 0) + '°' }),
      el('td', { class: 'num', text: fmt(s.el, 0) + '°' }), el('td', { text: STATE_ES[s.state] }), el('td', { text: PATH_ES[s.path] || s.path }),
      el('td', { class: 'num', text: s.tracked ? fmt(s.cn0, 0) : '–' }), el('td', { text: s.used ? 'sí' : 'no' })))))));
}

/* ------------------------------------------------------------------ line charts */
function niceMax(v) { if (!(v > 0)) return 1; const p = Math.pow(10, Math.floor(Math.log10(v))); for (const m of [1, 2, 2.5, 5, 10]) if (m * p >= v) return m * p; return 10 * p; }
function lineChart(host, xs, series, opts = {}) {
  const W = 520, H = 200, m = { l: 44, r: series.length > 1 ? 86 : 16, t: 12, b: 30 };
  const iw = W - m.l - m.r, ih = H - m.t - m.b;
  const all = series.flatMap((s) => s.values).filter((v) => v !== null && v !== undefined);
  const ymax = niceMax(Math.max(...all, opts.minMax || 0));
  const x = (v) => m.l + (v - xs[0]) / Math.max(1e-9, xs[xs.length - 1] - xs[0]) * iw;
  const y = (v) => m.t + ih - v / ymax * ih;
  const g = svg('svg', { viewBox: `0 0 ${W} ${H}`, role: 'img', 'aria-label': opts.aria || '' });
  const line = css('--line'), t2 = css('--text-2'), surf = css('--surface');
  for (let i = 0; i <= 4; i++) {
    const v = ymax * i / 4;
    g.append(svg('line', { x1: m.l, x2: m.l + iw, y1: y(v), y2: y(v), stroke: line, 'stroke-width': 1 }));
    const t = svg('text', { x: m.l - 6, y: y(v) + 4, 'font-size': 11, 'text-anchor': 'end', fill: t2 }); t.textContent = fmt(v, ymax < 10 ? 1 : 0); g.append(t);
  }
  const nt = 4;
  for (let i = 0; i <= nt; i++) {
    const v = xs[0] + (xs[xs.length - 1] - xs[0]) * i / nt;
    const t = svg('text', { x: x(v), y: H - 10, 'font-size': 11, 'text-anchor': i === 0 ? 'start' : (i === nt ? 'end' : 'middle'), fill: t2 });
    t.textContent = fmt(v, 0) + (i === nt ? ' s' : ''); g.append(t);
  }
  if (!all.length) { const t = svg('text', { x: m.l + iw / 2, y: m.t + ih / 2, 'font-size': 12, 'text-anchor': 'middle', fill: t2 }); t.textContent = opts.empty || 'sin datos'; g.append(t); }
  series.forEach((s, k) => {
    let d = '', pen = false;
    s.values.forEach((v, i) => { if (v === null || v === undefined) { pen = false; return; } d += (pen ? 'L' : 'M') + x(xs[i]).toFixed(1) + ',' + y(v).toFixed(1); pen = true; });
    g.append(svg('path', { d, fill: 'none', stroke: s.color, 'stroke-width': 2, 'stroke-linejoin': 'round', 'stroke-linecap': 'round' }));
    if (series.length > 1) {
      const last = [...s.values].reverse().find((v) => v !== null && v !== undefined);
      if (last !== undefined) {
        const yy = y(last) + 4 + (k === 0 ? -6 : 8) * (Math.abs(y(last) - y([...series[1 - k].values].reverse().find((v) => v !== null && v !== undefined) ?? -1e9)) < 12 ? 1 : 0);
        g.append(svg('circle', { cx: m.l + iw + 8, cy: yy - 4, r: 4, fill: s.color }));
        const t = svg('text', { x: m.l + iw + 16, y: yy, 'font-size': 11, fill: css('--text') }); t.textContent = s.name; g.append(t);
      }
    }
  });
  const cross = svg('line', { y1: m.t, y2: m.t + ih, stroke: t2, 'stroke-width': 1, visibility: 'hidden' });
  const dots = series.map((s) => svg('circle', { r: 4, fill: s.color, stroke: surf, 'stroke-width': 2, visibility: 'hidden' }));
  const hit = svg('rect', { x: m.l, y: m.t, width: iw, height: ih, fill: 'transparent' });
  hit.addEventListener('mousemove', (e) => {
    const r = hit.getBoundingClientRect(); const f = (e.clientX - r.left) / r.width;
    const i = Math.max(0, Math.min(xs.length - 1, Math.round(f * (xs.length - 1))));
    cross.setAttribute('x1', x(xs[i])); cross.setAttribute('x2', x(xs[i])); cross.setAttribute('visibility', 'visible');
    series.forEach((s, k) => { const v = s.values[i]; if (v === null || v === undefined) { dots[k].setAttribute('visibility', 'hidden'); return; } dots[k].setAttribute('cx', x(xs[i])); dots[k].setAttribute('cy', y(v)); dots[k].setAttribute('visibility', 'visible'); });
    tipShow(e, `t = ${fmt(xs[i], 0)} s<br>` + series.map((s) => `${s.name}: <strong>${s.values[i] === null || s.values[i] === undefined ? '–' : fmt(s.values[i], opts.nd ?? 0) + (opts.unit ? ' ' + opts.unit : '')}</strong>`).join('<br>'));
  });
  hit.addEventListener('mouseleave', () => { cross.setAttribute('visibility', 'hidden'); dots.forEach((d) => d.setAttribute('visibility', 'hidden')); tipHide(); });
  g.append(cross, ...dots, hit);
  host.replaceChildren(g);
}
function renderSeries(d) {
  const xs = d.rows.map((r) => r.t);
  lineChart($('chartSats'), xs, [
    { name: 'seguidos', color: css('--series-1'), values: d.rows.map((r) => r.n_tracked) },
    { name: 'usados', color: css('--series-2'), values: d.rows.map((r) => r.n_used) }], { aria: 'Satélites seguidos y usados durante la sesión', minMax: 4 });
  lineChart($('chartErr'), xs, [{ name: 'error esperado', color: css('--series-1'), values: d.rows.map((r) => (r.fix ? r.sigma_h_m : null)) }],
    { aria: 'Error horizontal esperado durante la sesión', unit: 'm', nd: 2, empty: 'sin solución en este punto' });
  const fixes = d.rows.filter((r) => r.fix).length;
  $('seriesInfo').textContent = `${d.rows.length} instantes en ${fmt(d.duration_s, 0)} s; con solución en ${fixes}`;
}

/* ------------------------------------------------------------------ base, link, map */
function kv(pairs) { const dl = el('dl', { class: 'kv' }); for (const [k, v] of pairs) dl.append(el('dt', { text: k }), el('dd', { text: v })); return dl; }
function renderLink(src, bl, cov) {
  const body = $('linkBody'); body.replaceChildren();
  $('mapWrap').hidden = src !== 'ntrip';
  $('linkTitle').textContent = src === 'radio' ? 'Estación base y enlace de radio' : (src === 'ntrip' ? 'Estación base y NTRIP' : 'Estación base y enlace');
  if (src === 'off') { body.append(el('p', { class: 'hint', text: 'Sin estación base: el receptor trabaja en autónomo (SPP). Active las correcciones RTK en el formulario.' })); return; }
  if (bl && bl.error) body.append(note(bl.error, 'err'));
  if (bl && !bl.error) {
    const b = bl.base;
    const name = b.station ? `${b.station.station} · ${b.station.name} (${b.station.network}, mountpoint ${b.station.mountpoint})` : (b.placement === 'world' ? 'dentro de la escena' : 'coordenadas personalizadas');
    body.append(kv([
      ['Base', name],
      ['Posición', `${b.lat.toFixed(5)}°, ${b.lon.toFixed(5)}°, h ${fmt(b.h, 1)} m`],
      ['Línea base (base–rover)', bl.baseline_km < 1 ? fmt(bl.baseline_km * 1000, 0, 'm') : fmt(bl.baseline_km, 2, 'km')],
      ['¿Puede fijar ambigüedades?', bl.can_fix ? `sí; primer fix en ~${fmt(bl.time_to_fix_s, 0)} s` : `no: supera los ${fmt(bl.max_fix_baseline_km, 0)} km del modelo (queda en float)`],
      ['Error en RTK fixed (1σ)', `${fmt(bl.sigma_fixed_h_m * 100, 1)} cm horizontal, ${fmt(bl.sigma_fixed_v_m * 100, 1)} cm vertical`],
      ['Error en RTK float (suelo)', fmt(bl.sigma_float_h_m, 2, 'm')],
      ['DGNSS: residuo atmosférico', fmt(bl.dgnss_atmosphere_fraction * 100, 0) + ' % del autónomo'],
    ]));
    body.append(el('p', { class: 'hint', text: 'El modelo RTK usa la longitud de la línea base: el error en fixed y float crece en ppm, el tiempo hasta fijar crece con la distancia, no se fija más allá del máximo y el residuo DGNSS se decorrela con ella. Son valores del modelo de comportamiento (supuestos salvo el 0,01 m + 1 ppm del datasheet), no una predicción calibrada.' }));
  }
  if (src === 'radio') {
    if (cov && cov.error) body.append(note(cov.error, cov.error.startsWith('Marque') ? 'warn' : 'err'));
    if (cov && !cov.error) {
      const p = cov.point, st = cov.stats;
      const head = ['', 'Potencia', 'Margen', 'Mensajes entregados', 'Obstáculos', 'Suelo', 'Fachadas'];
      const names = { rays: 'Rayos sobre la escena', log_distance: 'Log-distancia' };
      const rows = Object.entries(p.models).map(([k, r]) => el('tr', {}, el('td', { text: names[k] + (k === p.model ? ' (elegido)' : '') }),
        el('td', { class: 'num', text: fmt(r.power_dbm, 1, 'dBm') }), el('td', { class: 'num', text: fmt(r.margin_db, 1, 'dB') }),
        el('td', { class: 'num', text: fmt(r.p_delivered * 100, 0) + ' %' }), el('td', { class: 'num', text: r.los ? 'visión directa' : fmt(r.obstruction_db + r.foliage_db, 1, 'dB') }),
        el('td', { class: 'num', text: k === 'rays' ? fmt(r.ground_factor_db, 1, 'dB') : '–' }), el('td', { class: 'num', text: k === 'rays' ? `${r.n_walls} reflexiones` : '–' })));
      body.append(el('h3', { text: 'Enlace en el punto del rover', style: 'font-size:13px;margin:12px 0 0' }),
        el('div', { class: 'scroll' }, el('table', {}, el('thead', {}, el('tr', {}, ...head.map((h, i) => el('th', { text: h, class: i ? 'num' : null })))), el('tbody', {}, ...rows))));
      body.append(kv([
        ['Distancia base–rover', fmt(p.models[p.model].distance_m, 1, 'm')],
        ['Antenas sobre el suelo', p.models.rays ? `base ${fmt(p.models.rays.h_tx_m, 2)} m, rover ${fmt(p.models.rays.h_rx_m, 2)} m` : '–'],
        ['Cobertura de la escena', `${fmt(st.covered_fraction * 100, 1)} % de las celdas por encima de la sensibilidad; ${fmt(st.delivered_fraction * 100, 1)} % de mensajes entregados con el desvanecimiento`],
        ['Margen mínimo / mediano', `${fmt(st.margin_min_db, 1)} / ${fmt(st.margin_median_db, 1)} dB`],
        ['Celdas con visión directa de la base', fmt(st.los_fraction * 100, 0) + ' %'],
        ['Malla del mapa', `${cov.nx} × ${cov.ny} celdas de ${fmt(cov.resolution_m, 1)} m, antena del rover a ${fmt(cov.rover_height_m, 2)} m del suelo`],
      ]));
      body.append(el('p', { class: 'hint', text: 'Modelo geométrico sin calibrar: rayos de espacio libre, pérdida por cada muro atravesado (ITU-R P.2040), reflexión en el suelo sumada coherentemente y un rebote en fachadas sumado en potencia. No hay difracción en esquinas ni tejados: tras un edificio la cobertura real suele ser mejor que la mostrada. El desvanecimiento aleatorio no se dibuja en el mapa.' }));
    }
  }
}
function renderCoverage(cov) {
  S.cov = null; S.covImg = null;
  const lg = $('covLegend');
  if (!cov || cov.error) { lg.hidden = true; drawScene(); return; }
  S.cov = cov;
  const img = new Image(); img.onload = () => { if (S.cov === cov) { S.covImg = img; drawScene(); } }; img.src = cov.image;
  const c = cov.legend.colors;
  lg.replaceChildren(el('div', { text: 'Margen del enlace de radio' }),
    el('div', { class: 'bar', style: `background:linear-gradient(90deg, ${c[0]} 0%, ${c[1]} ${cov.legend.zero_at * 100}%, ${c[2]} 100%)` }),
    el('div', { class: 'ticks' }, el('span', { text: '≤ −20 dB' }), el('span', { text: '0: sensibilidad' }), el('span', { text: '≥ +40 dB' })));
  lg.hidden = !$('covToggle').checked;
}

function loadLeaflet() {
  if (S.mapState !== 'none') return;
  S.mapState = 'loading';
  const fail = () => { if (S.mapState === 'loading') { S.mapState = 'fallback'; drawMap(); } };
  const link = el('link', { rel: 'stylesheet', href: 'https://unpkg.com/leaflet@1.9.4/dist/leaflet.css' });
  const sc = el('script', { src: 'https://unpkg.com/leaflet@1.9.4/dist/leaflet.js' });
  sc.onload = () => { if (S.mapState === 'loading' && window.L) { S.mapState = 'leaflet'; drawMap(); } };
  sc.onerror = fail; setTimeout(fail, 6000);
  document.head.append(link, sc);
}
function mapPoints() {
  const st = (S.stations.stations || []).filter((s) => S.regional || s.network === S.stations.ign_network);
  const b = S.baseline && !S.baseline.error ? S.baseline : null;
  return { st, base: b ? b.base : null, rover: b ? b.rover : null, km: b ? b.baseline_km : null };
}
function pickStation(s) { S.form['corrections.base.station'] = s.mountpoint; setValue('corrections.base.placement', 'ign_station'); renderBaseBox(); }
function pickCustom(lat, lon) {
  if (S.form['corrections.base.placement'] !== 'custom') return;
  S.form['corrections.base.lat'] = Math.round(lat * 1e5) / 1e5; S.form['corrections.base.lon'] = Math.round(lon * 1e5) / 1e5;
  if (S.form['corrections.base.h'] === null || S.form['corrections.base.h'] === undefined) S.form['corrections.base.h'] = S.form['origin.h'];
  setValue('corrections.base.placement', 'custom'); renderBaseBox();
}
function drawMap() {
  if (S.form['corrections.source'] !== 'ntrip') return;
  if (S.mapState === 'none') { loadLeaflet(); }
  const { st, base, rover, km } = mapPoints();
  const hint = $('mapHint');
  const custom = S.form['corrections.base.placement'] === 'custom';
  const tail = custom ? ' Clic en el mapa: coloca la base.' : ' Clic en una estación: la elige como base.';
  if (S.mapState === 'leaflet') {
    $('map').hidden = false; $('mapFallback').hidden = true;
    const L = window.L;
    if (!S.map) {
      S.map = L.map('map', { zoomSnap: 0.25 }).setView([40.2, -3.7], 6);
      L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png', { maxZoom: 18, attribution: '© OpenStreetMap' }).addTo(S.map);
      S.mapLayer = L.layerGroup().addTo(S.map);
      S.map.on('click', (e) => pickCustom(e.latlng.lat, e.latlng.lng));
    }
    S.mapLayer.clearLayers();
    for (const s of st) {
      const ign = s.network === S.stations.ign_network;
      L.circleMarker([s.lat, s.lon], { radius: ign ? 5 : 4, color: '#ffffff', weight: 1.5, fillColor: ign ? '#2a78d6' : '#8d8c86', fillOpacity: 1 })
        .bindTooltip(stationLabel(s)).on('click', (e) => { L.DomEvent.stopPropagation(e); pickStation(s); }).addTo(S.mapLayer);
    }
    if (base && rover) {
      L.polyline([[base.lat, base.lon], [rover.lat, rover.lon]], { color: '#0b0b0b', weight: 2, dashArray: '6 5' }).addTo(S.mapLayer);
      L.circleMarker([rover.lat, rover.lon], { radius: 7, color: '#ffffff', weight: 2, fillColor: '#2a78d6', fillOpacity: 1 }).bindTooltip('rover (escena)', { permanent: true, direction: 'left' }).addTo(S.mapLayer);
      L.circleMarker([base.lat, base.lon], { radius: 9, color: '#ffffff', weight: 2, fillColor: '#eb6834', fillOpacity: 1 })
        .bindTooltip('base' + (base.station ? ' ' + base.station.station : '') + ' · ' + fmt(km, 1, 'km'), { permanent: true, direction: 'right' }).addTo(S.mapLayer);
      const key = [base.lat, base.lon, rover.lat, rover.lon].join(',');
      if (key !== S.lastBaseKey) { S.lastBaseKey = key; S.map.fitBounds(L.latLngBounds([[base.lat, base.lon], [rover.lat, rover.lon]]).pad(0.6), { maxZoom: 12 }); }
    }
    setTimeout(() => S.map.invalidateSize(), 0);
    hint.textContent = 'Puntos azules: estaciones ERGNSS del IGN; naranja: base elegida.' + tail;
    return;
  }
  if (S.mapState !== 'fallback') { hint.textContent = 'Cargando el mapa…'; return; }
  // no internet: schematic plot of the stations (equirectangular), still clickable
  $('map').hidden = true; const c = $('mapFallback'); c.hidden = false;
  const ctx = c.getContext('2d');
  // the Iberian peninsula and the Balearic islands, widened only to hold the chosen base and the rover (the
  // stations of the Canary islands and the Azores are in the list but outside this sketch unless chosen)
  const pts = [].concat(base ? [[base.lon, base.lat]] : [], rover ? [[rover.lon, rover.lat]] : []);
  const x0 = Math.min(...pts.map((p) => p[0]), -9.6) - 0.6, x1 = Math.max(...pts.map((p) => p[0]), 4.4) + 0.6;
  const y0 = Math.min(...pts.map((p) => p[1]), 35.8) - 0.5, y1 = Math.max(...pts.map((p) => p[1]), 43.9) + 0.5;
  const kx = Math.cos(40 * Math.PI / 180);
  const s = Math.min(c.width / ((x1 - x0) * kx), c.height / (y1 - y0));
  const ox = (c.width - (x1 - x0) * kx * s) / 2, oy = (c.height - (y1 - y0) * s) / 2;
  const P = (lon, lat) => [ox + (lon - x0) * kx * s, c.height - oy - (lat - y0) * s];
  S.mapInv = (X, Y) => [x0 + (X - ox) / (kx * s), y0 + (c.height - oy - Y) / s];
  S.mapProj = P;
  ctx.fillStyle = css('--surface-2'); ctx.fillRect(0, 0, c.width, c.height);
  ctx.strokeStyle = css('--line'); ctx.fillStyle = css('--muted'); ctx.font = '11px system-ui'; ctx.lineWidth = 1;
  for (let lo = Math.ceil(x0); lo <= x1; lo += 2) { const [X] = P(lo, y0); ctx.beginPath(); ctx.moveTo(X, 0); ctx.lineTo(X, c.height); ctx.stroke(); ctx.fillText(lo + '°', X + 3, c.height - 5); }
  for (let la = Math.ceil(y0); la <= y1; la += 2) { const [, Y] = P(x0, la); ctx.beginPath(); ctx.moveTo(0, Y); ctx.lineTo(c.width, Y); ctx.stroke(); ctx.fillText(la + '°', 4, Y - 3); }
  for (const q of st) { const [X, Y] = P(q.lon, q.lat); ctx.beginPath(); ctx.arc(X, Y, 4, 0, 2 * Math.PI); ctx.fillStyle = q.network === S.stations.ign_network ? '#2a78d6' : '#8d8c86'; ctx.fill(); ctx.strokeStyle = '#fff'; ctx.lineWidth = 1.5; ctx.stroke(); }
  if (base && rover) {
    const [a, b] = P(base.lon, base.lat), [p, q] = P(rover.lon, rover.lat);
    ctx.setLineDash([6, 5]); ctx.strokeStyle = css('--text'); ctx.lineWidth = 1.5; ctx.beginPath(); ctx.moveTo(a, b); ctx.lineTo(p, q); ctx.stroke(); ctx.setLineDash([]);
    ctx.beginPath(); ctx.arc(p, q, 6, 0, 2 * Math.PI); ctx.fillStyle = '#2a78d6'; ctx.fill(); ctx.strokeStyle = '#fff'; ctx.lineWidth = 2; ctx.stroke();
    ctx.beginPath(); ctx.arc(a, b, 8, 0, 2 * Math.PI); ctx.fillStyle = '#eb6834'; ctx.fill(); ctx.stroke();
    ctx.fillStyle = css('--text'); ctx.font = '600 12px system-ui';
    ctx.fillText('base' + (base.station ? ' ' + base.station.station : '') + ' · ' + fmt(km, 1, 'km'), a + 12, b - 8); ctx.fillText('rover', p + 10, q + 16);
  }
  hint.textContent = 'Sin conexión para el mapa base: esquema de las estaciones por latitud y longitud.' + tail;
}
function initMapFallback() {
  const c = $('mapFallback');
  c.addEventListener('click', (e) => {
    if (!S.mapInv) return;
    const r = c.getBoundingClientRect(); const k = c.width / r.width;
    const X = (e.clientX - r.left) * k, Y = (e.clientY - r.top) * k;
    let best = null, bd = 12;
    for (const s of mapPoints().st) { const [a, b] = S.mapProj(s.lon, s.lat); const d = Math.hypot(a - X, b - Y); if (d < bd) { bd = d; best = s; } }
    if (best) pickStation(best); else { const [lon, lat] = S.mapInv(X, Y); pickCustom(lat, lon); }
  });
}

/* ------------------------------------------------------------------ refresh */
function schedule() { clearTimeout(S.timer); S.timer = setTimeout(refresh, 350); }
function showWeather(stale) {
  const box = $('weatherInfo');
  if (!box) return;
  if (S.form['atmosphere.troposphere.source'] !== 'open_meteo') { box.replaceChildren(); return; }
  post('/api/preview/weather').then((w) => {
    if (stale() || !$('weatherInfo')) return;
    if (w.ok === undefined) { box.replaceChildren(note(w.error || 'sin respuesta', 'warn')); return; }
    box.replaceChildren(w.ok
      ? el('p', { class: 'help', text: `Open-Meteo, ${w.day}${w.forecast ? ' (predicción)' : ''}: ${fmt(w.pressure_hpa, 0)} hPa, ${fmt(w.temperature_c, 1)} °C, humedad ${fmt(w.rel_humidity * 100, 0)} % a la altura de la escena.` })
      : note(`Open-Meteo no tiene datos para ${w.day} (${w.reason}). Se usa el sorteo aleatorio, también en el YAML guardado (on_error: random).`, 'warn'));
  }).catch(() => {});
}
function refresh() {
  const seq = ++S.seq;
  const stale = () => seq !== S.seq;
  const src = S.form['corrections.source'];
  $('sceneBusy').hidden = false;
  banner('');
  return post('/api/yaml', { filename: $('fileName').value }).then((y) => {
    if (stale()) return null;
    if (y.error) { $('yamlText').textContent = ''; $('commands').replaceChildren(note(y.error, 'warn')); S.resolvedBase = null; } else {
      $('yamlText').textContent = y.yaml; S.resolvedBase = y.base; renderCommands(y.commands, 'Al guardar como ' + y.filename + ' en ' + S.saveDir + ':');
    }
    renderBaseBox();
    return Promise.all([post('/api/preview/sky'),
      src !== 'off' ? post('/api/preview/baseline') : Promise.resolve(null),
      src === 'radio' ? post('/api/preview/coverage') : Promise.resolve(null)]);
  }).then((res) => {
    if (!res || stale()) return null;
    const sky = res[0], bl = res[1], cov = res[2];
    if (sky.error) { $('notes').replaceChildren(note(sky.error, 'err')); $('skyPlot').replaceChildren(); $('skyStats').replaceChildren(); } else renderSky(sky);
    S.baseline = bl;
    if (bl && bl.cercana3) { S.cercana = bl.cercana3; renderBaseBox(); }
    renderCoverage(cov); renderLink(src, bl, cov); drawMap(); drawScene();
    $('sceneBusy').hidden = true;
    showWeather(stale);
    return post('/api/preview/series');
  }).then((ser) => {
    if (!ser || stale()) return;
    if (ser.error) { $('seriesInfo').textContent = ser.error; $('chartSats').replaceChildren(); $('chartErr').replaceChildren(); } else renderSeries(ser);
  }).catch((e) => {
    if (!stale()) banner('No se pudo completar la vista previa (' + e.message + ').');
  }).then(() => { if (!stale()) $('sceneBusy').hidden = true; });
}
function renderCommands(cmds, title) {
  const box = $('commands'); box.replaceChildren(el('p', { class: 'hint', text: title }));
  for (const c of cmds) box.append(el('div', { class: 'cmd' }, el('div', { class: 't', text: c.title }), el('pre', { text: c.cmd })));
}

/* ------------------------------------------------------------------ load / save / run */
function applyLoaded(d) {
  S.base = d.base; S.form = d.form; S.cercana = null; S.lastBaseKey = '';
  renderForm(); loadScene(); refresh();
}
function init() {
  return getJson('/api/init').then((d) => {
    if (d.error) { banner(d.error); return; }
    Object.assign(S, { schema: d.schema, scenes: d.scenes, configs: d.configs, stations: d.stations, saveDir: d.save_dir });
    const sel = $('cfgSelect');
    const fill = (configs, cur) => sel.replaceChildren(...configs.map((c) => el('option', { value: c.path, text: c.name, selected: c.path === cur })));
    fill(d.configs, d.config_path);
    S.fillConfigs = fill;
    initCanvas(); initMapFallback();
    $('btnLoad').addEventListener('click', () => {
      post('/api/load', { path: sel.value }).then((r) => { if (r.error) banner(r.error); else applyLoaded(r); });
    });
    $('fileYaml').addEventListener('change', (e) => {
      const f = e.target.files[0]; if (!f) return;
      f.text().then((text) => post('/api/load', { yaml: text, name: f.name })).then((r) => {
        if (r.error) banner('No se pudo leer ' + f.name + ': ' + r.error); else { applyLoaded(r); $('fileName').value = f.name; }
        e.target.value = '';
      });
    });
    $('fileName').addEventListener('change', schedule);
    $('btnSave').addEventListener('click', () => {
      post('/api/save', { filename: $('fileName').value }).then((r) => {
        if (r.error) { $('saveInfo').replaceChildren(note(r.error, 'err')); return; }
        $('saveInfo').textContent = 'Guardado en ' + r.path + ' y leído de vuelta con load_config.';
        $('yamlText').textContent = r.yaml; renderCommands(r.commands, 'Órdenes para usarlo:'); S.fillConfigs(r.configs, r.path);
      });
    });
    $('btnDownload').addEventListener('click', () => {
      post('/api/yaml', { filename: $('fileName').value }).then((r) => {
        if (r.error) { $('saveInfo').replaceChildren(note(r.error, 'err')); return; }
        const a = el('a', { href: URL.createObjectURL(new Blob([r.yaml], { type: 'text/yaml' })), download: r.filename });
        document.body.append(a); a.click(); a.remove();
      });
    });
    $('btnRun').addEventListener('click', runStatic);
    applyLoaded(d);
  }).catch((e) => banner('No se pudo iniciar el configurador (' + e.message + ').'));
}
function runStatic() {
  const box = $('runBody'); box.replaceChildren(el('p', { class: 'hint', text: 'Simulando… (puede tardar un minuto)' }));
  $('btnRun').disabled = true;
  return post('/api/preview/run').then((r) => {
    if (r.error) { box.replaceChildren(note(r.error, 'err')); return; }
    const pct = (v) => fmt(v * 100, 0) + ' %';
    box.replaceChildren(kv([
      ['Épocas', `${r.epochs} cada ${fmt(r.step_s, 0)} s desde ${r.t0_utc.replace('T', ' ').replace('Z', ' UTC')}`],
      ['Con solución válida', pct(r.fix_fraction)],
      ['Estado de la solución', Object.entries(r.states).map((kvp) => `${kvp[0]} ${pct(kvp[1])}`).join(' · ')],
      ['Primer RTK fixed', r.time_to_first_fix_s === null ? 'no se alcanza' : fmt(r.time_to_first_fix_s, 0, 's')],
      ['Error horizontal', `mediana ${fmt(r.herr_median_m, 3, 'm')}, percentil 95 ${fmt(r.herr_p95_m, 3, 'm')}` + (r.herr_fixed_median_m !== null ? `; en fixed ${fmt(r.herr_fixed_median_m, 3, 'm')}` : '')],
      ['Correcciones entregadas', r.link_delivered === null ? 'sin correcciones' : pct(r.link_delivered)],
      ['Satélites usados (mediana)', fmt(r.n_used_median, 0)],
    ]));
  }).catch((e) => box.replaceChildren(note('Fallo de la simulación: ' + e.message, 'err')))
    .then(() => { $('btnRun').disabled = false; });
}
init();
