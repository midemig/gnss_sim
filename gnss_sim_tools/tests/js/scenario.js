/* Drives the page like a user (after dom_stub.js and app.js): default state, NTRIP with an IGN station, radio with
   the base clicked on the scene, save, future date. Writes what the page drew to OUT (JSON) for the test. */
var __out = { states: {}, checks: [] };
function __check(name, ok, info) { __out.checks.push({ name: name, ok: !!ok, info: info === undefined ? null : info }); if (!ok) __errors.push('check failed: ' + name + ' ' + JSON.stringify(info)); }
function __snap(name) {
  var g = function (id) { return document.getElementById(id); };
  var svgOf = function (id) { var s = g(id).querySelector('svg'); return s ? s.toMarkup() : null; };
  __out.states[name] = {
    form: JSON.parse(JSON.stringify(S.form)),
    sky_svg: svgOf('skyPlot'), chart_sats_svg: svgOf('chartSats'), chart_err_svg: svgOf('chartErr'),
    sky_stats: g('skyStats').children.map(function (t) { return t.textContent; }),
    sky_hint: g('skyHint').textContent, notes: g('notes').children.map(function (n) { return n.textContent; }),
    series_info: g('seriesInfo').textContent, link_title: g('linkTitle').textContent, link_text: g('linkBody').textContent,
    base_box: g('baseBox') ? g('baseBox').textContent : null, date_info: g('dateInfo').textContent,
    weather: g('weatherInfo') ? g('weatherInfo').textContent : null,
    banner: g('banner').hidden ? '' : g('banner').textContent, map_hint: g('mapHint').textContent, map_state: S.mapState,
    scene_canvas: { width: g('sceneCanvas').width, height: g('sceneCanvas').height, log: (g('sceneCanvas').drawLog || []).slice(S.sceneLogStart || 0) },
    map_canvas: { width: g('mapFallback').width, height: g('mapFallback').height, log: (g('mapFallback').drawLog || []).slice(S.mapLogStart || 0) },
    cov_legend_hidden: g('covLegend').hidden, yaml: g('yamlText').textContent,
    commands: g('commands').querySelectorAll('pre').map(function (p) { return p.textContent; }),
    visible_fields: document.querySelectorAll('.field[data-key]').filter(function (r) { return !r.hidden; }).map(function (r) { return r.dataset.key; }),
    save_info: g('saveInfo').textContent, run: g('runBody').textContent,
  };
}
/* keep only the drawing calls of the last repaint of each canvas */
var __drawScene = drawScene; drawScene = function () { var c = document.getElementById('sceneCanvas'); S.sceneLogStart = (c.drawLog || []).length; __drawScene(); };
var __drawMap = drawMap; drawMap = function () { var c = document.getElementById('mapFallback'); S.mapLogStart = (c.drawLog || []).length; __drawMap(); };
function __set(id, value, ev) { var e = document.getElementById(id); if (!e) { __errors.push('no control ' + id); return; } e.value = String(value); e.dispatch(ev || 'change'); }
function __steps(list) { var i = 0; setTimeout(function next() { if (i >= list.length) return; var f = list[i++]; try { f(); } catch (e) { __errors.push('step ' + i + ': ' + e + '\n' + e.stack); console.log('STEP ERROR', e, e.stack); } setTimeout(next, 20000); }, 20000); }
/* each step runs 20 virtual seconds after the previous one: the debounce (350 ms), the requests (synchronous here)
   and the Leaflet timeout (6 s, -> schematic map) have all elapsed */
__steps([
  function () { __set('f_session_start_utc', typeof DATE === 'undefined' ? '2026-12-15' : DATE); document.getElementById('f_session_start_utc_t').value = '11:00'; document.getElementById('f_session_start_utc_t').dispatch('change'); },
  function () {
    __snap('default');
    var s = __out.states.default;
    __check('form rendered', s.visible_fields.length > 15, s.visible_fields.length);
    __check('sky plot drawn', s.sky_svg && s.sky_svg.indexOf('<circle') > 0);
    __check('series drawn', s.chart_sats_svg && s.chart_err_svg);
    __check('scene drawn', s.scene_canvas.log.some(function (c) { return c[0] === 'drawImage'; }));
    __check('no radio fields without radio', s.visible_fields.every(function (k) { return k.indexOf('corrections.radio') < 0; }));
    __check('yaml shown', s.yaml.indexOf('session:') >= 0);
    __set('f_corrections_source', 'ntrip');
  },
  function () {
    __snap('ntrip_cercana3');
    var s = __out.states.ntrip_cercana3;
    __check('CERCANA3 names the nearest station', /CERCANA3.*MAD1/.test(s.base_box), s.base_box);
    __check('baseline shown', /Línea base/.test(s.link_text), s.link_text);
    __check('schematic map when Leaflet cannot load', s.map_state === 'fallback' && s.map_canvas.log.length > 50, s.map_state);
    var r = document.getElementById('baseBox').querySelectorAll('input').filter(function (i) { return i.attrs.value === 'ign_station'; })[0];
    r.checked = true; r.dispatch('change');
    var sel = document.getElementById('baseBox').querySelector('select'); sel.value = 'YEBE3M'; sel.dispatch('change');
  },
  function () {
    __snap('ntrip_station');
    var s = __out.states.ntrip_station;
    __check('station chosen', s.form['corrections.base.station'] === 'YEBE3M' && /YEBE/.test(s.link_text), s.link_text);
    __check('yaml has the station position', /lat: 40\.52/.test(s.yaml));
    /* click a station on the schematic map: the one nearest to Madrid's marker position */
    var st = S.stations.stations.filter(function (q) { return q.mountpoint === 'MAD13M'; })[0], p = S.mapProj(st.lon, st.lat);
    document.getElementById('mapFallback').clientWidth = 900;
    document.getElementById('mapFallback').dispatch('click', { clientX: p[0], clientY: p[1] });
  },
  function () {
    __check('map click selects a station', S.form['corrections.base.station'] === 'MAD13M', S.form['corrections.base.station']);
    __set('f_corrections_source', 'radio');
  },
  function () {
    var s0 = S.form['corrections.base.world_xy'];
    __check('radio asks for the base position', s0 === null && S.place === 'base' && /Marque|Falta/.test(document.getElementById('baseBox').textContent + document.getElementById('linkBody').textContent));
    var c = document.getElementById('sceneCanvas'), p = w2c(150, 60), k = c.clientWidth / c.width;
    c.dispatch('pointerdown', { clientX: p[0] * k, clientY: p[1] * k, pointerId: 1 });
    c.dispatch('pointerup', { clientX: p[0] * k, clientY: p[1] * k, pointerId: 1 });
  },
  function () { __set('f_corrections_radio_tx_power_dbm', '0'); },
  function () {
    __snap('radio');
    var s = __out.states.radio;
    __check('base placed by the click', Math.abs(s.form['corrections.base.world_xy'][0] - 150) < 0.2 && Math.abs(s.form['corrections.base.world_xy'][1] - 60) < 0.2, s.form['corrections.base.world_xy']);
    __check('coverage overlay drawn', s.scene_canvas.log.filter(function (c) { return c[0] === 'drawImage'; }).length === 2 && !s.cov_legend_hidden);
    __check('link budget shown', /Rayos sobre la escena/.test(s.link_text) && /Log-distancia/.test(s.link_text), s.link_text);
    __check('radio fields visible', s.visible_fields.indexOf('corrections.radio.freq_mhz') >= 0 && s.visible_fields.indexOf('corrections.internet.latency_mean_s') < 0);
    /* move the rover by clicking in rover mode */
    document.getElementById('placeRover').click();
    var c = document.getElementById('sceneCanvas'), p = w2c(60, 20), k = c.clientWidth / c.width;
    c.dispatch('pointerdown', { clientX: p[0] * k, clientY: p[1] * k, pointerId: 1 });
    c.dispatch('pointerup', { clientX: p[0] * k, clientY: p[1] * k, pointerId: 1 });
  },
  function () {
    __check('rover moved by the click', Math.abs(S.form['session.rover_xy'][0] - 60) < 0.2, S.form['session.rover_xy']);
    document.getElementById('fileName').value = 'prueba_js.yaml'; document.getElementById('btnSave').click();
  },
  function () {
    __snap('radio_saved');
    __check('saved', /Guardado en .*prueba_js\.yaml/.test(__out.states.radio_saved.save_info), __out.states.radio_saved.save_info);
    __set('f_session_start_utc', '2027-03-01');
  },
  function () {
    __snap('future');
    var s = __out.states.future;
    __check('future date flagged', /futuro/.test(s.date_info) && s.notes.some(function (n) { return /futuro/.test(n); }), s.notes);
    __check('still a sky plot', s.sky_svg && s.sky_svg.indexOf('<circle') > 0);
    __check('no banner', s.banner === '', s.banner);
    __out.requests = __requests; __out.errors = __errors;
    host.writeFile(OUT, JSON.stringify(__out));
  },
]);
