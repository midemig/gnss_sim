/* A minimal DOM for running the configurator's app.js in Qt's JavaScript engine (jsrun.cpp): elements are plain
   objects, the canvas 2D context records the drawing calls, fetch goes to the running server through host.http and
   timers are virtual (__tick runs them). Not a browser: no layout, no CSS, no real events. */
var __errors = [];
var __timers = [], __now = 0, __tid = 0;
function setTimeout(fn, ms) { __timers.push({ id: ++__tid, t: __now + (ms || 0), fn: fn }); return __tid; }
function clearTimeout(id) { __timers = __timers.filter(function (x) { return x.id !== id; }); }
function __tick() {
  if (!__timers.length) return false;
  __timers.sort(function (a, b) { return a.t - b.t; });
  var x = __timers.shift(); __now = Math.max(__now, x.t);
  try { x.fn(); } catch (e) { __errors.push('timer: ' + e + '\n' + e.stack); console.log('TIMER ERROR', e, e.stack); }
  return true;
}
if (!Array.prototype.flatMap) Array.prototype.flatMap = function (f) { return [].concat.apply([], this.map(f)); };
if (!Object.fromEntries) Object.fromEntries = function (it) { var o = {}; Array.from(it).forEach(function (p) { o[p[0]] = p[1]; }); return o; };
if (!Object.entries) Object.entries = function (o) { return Object.keys(o).map(function (k) { return [k, o[k]]; }); };

var __byId = {};
function Elem(tag, ns) {
  this.tagName = tag; this.ns = ns || null; this.attrs = {}; this.children = []; this.parent = null; this.listeners = {};
  this.style = {}; this.dataset = {}; this._text = ''; this.hidden = false; this.disabled = false; this.value = '';
  this.checked = false; this.files = []; this.width = 300; this.height = 150; this.clientWidth = 900; this.offsetWidth = 120; this.offsetHeight = 40;
  var self = this;
  this.classList = {
    toggle: function (c, on) { var s = (self.className || '').split(' ').filter(function (x) { return x && x !== c; }); if (on) s.push(c); self.className = s.join(' '); },
    contains: function (c) { return (self.className || '').split(' ').indexOf(c) >= 0; },
    add: function (c) { this.toggle(c, true); }, remove: function (c) { this.toggle(c, false); } };
  this.className = '';
}
Elem.prototype.setAttribute = function (k, v) {
  v = String(v); this.attrs[k] = v;
  if (k === 'id') { this.id = v; __byId[v] = this; }
  if (k === 'class') this.className = v;
  if (k === 'value') this.value = v;
  if (k === 'checked') this.checked = true;
  if (k === 'selected') this.selected = true;
  if (k === 'hidden') this.hidden = true;
  if (k === 'disabled') this.disabled = true;
  if (k === 'open') this.open = true;
  if (k.indexOf('data-') === 0) this.dataset[k.slice(5)] = v;
  if (k === 'width' || k === 'height') { if (this.tagName === 'canvas') this[k] = Number(v); }
};
Elem.prototype.getAttribute = function (k) { return k in this.attrs ? this.attrs[k] : null; };
Elem.prototype.append = function () {
  for (var i = 0; i < arguments.length; i++) {
    var k = arguments[i];
    if (k === null || k === undefined) continue;
    if (!(k instanceof Elem)) { var t = new Elem('#text'); t._text = String(k); k = t; }
    if (k.parent) k.remove();
    k.parent = this; this.children.push(k);
    if (this.tagName === 'select' && k.tagName === 'option' && k.selected) this.value = k.value;
  }
};
Elem.prototype.remove = function () { if (this.parent) { var c = this.parent.children; c.splice(c.indexOf(this), 1); this.parent = null; } };
Elem.prototype.replaceChildren = function () { this.children.slice().forEach(function (c) { c.parent = null; }); this.children = []; this._text = ''; this.append.apply(this, arguments); };
Elem.prototype.addEventListener = function (ev, fn) { (this.listeners[ev] = this.listeners[ev] || []).push(fn); };
Elem.prototype.dispatch = function (ev, props) {
  var e = Object.assign({ type: ev, target: this, preventDefault: function () {}, stopPropagation: function () {} }, props || {});
  (this.listeners[ev] || []).slice().forEach(function (fn) { fn(e); });
  if (ev === 'load' && this.onload) this.onload(e);
};
Elem.prototype.click = function () { this.dispatch('click'); };
Elem.prototype.getBoundingClientRect = function () { return { left: 0, top: 0, width: this.clientWidth, height: this.clientWidth * this.height / Math.max(1, this.width) }; };
Elem.prototype.setPointerCapture = function () {};
Elem.prototype.walk = function (fn) { fn(this); this.children.forEach(function (c) { c.walk(fn); }); };
function __match(e, sel) {      // 'tag', '.class', 'tag.class', '[attr]', combinations
  var m = /^([a-z0-9]*)((?:\.[\w-]+)*)(?:\[([\w-]+)\])?$/.exec(sel);
  if (!m) throw new Error('selector not supported by the stub: ' + sel);
  if (m[1] && e.tagName !== m[1]) return false;
  var cls = m[2] ? m[2].split('.').filter(Boolean) : [];
  for (var i = 0; i < cls.length; i++) if (!e.classList.contains(cls[i])) return false;
  if (m[3] && !(m[3] in e.attrs)) return false;
  return e.tagName !== '#text';
}
Elem.prototype.querySelectorAll = function (sel) { var out = [], root = this; this.walk(function (e) { if (e !== root && __match(e, sel)) out.push(e); }); return out; };
Elem.prototype.querySelector = function (sel) { return this.querySelectorAll(sel)[0] || null; };
Object.defineProperty(Elem.prototype, 'textContent', {
  get: function () { return this._text + this.children.map(function (c) { return c.textContent; }).join(''); },
  set: function (v) { this.replaceChildren(); this._text = String(v); } });
Object.defineProperty(Elem.prototype, 'innerHTML', { get: function () { return this._html || ''; }, set: function (v) { this.replaceChildren(); this._html = String(v); } });
Object.defineProperty(Elem.prototype, 'src', { get: function () { return this._src; }, set: function (v) { this._src = v; var s = this; setTimeout(function () { if (s.tagName === 'img') s.dispatch('load'); }, 1); } });
Elem.prototype.getContext = function () {
  if (this._ctx) return this._ctx;
  var log = this.drawLog = [], state = { font: '10px sans-serif' };
  this._ctx = new Proxy({}, {
    get: function (t, p) {
      if (p in state) return state[p];
      if (p === 'measureText') return function (s) { var px = parseFloat(/([\d.]+)px/.exec(state.font)[1]); return { width: 0.56 * px * String(s).length }; };
      return function () { log.push([p].concat(Array.prototype.slice.call(arguments).map(function (a) { return a instanceof Elem ? { image: a._src } : a; }))); };
    },
    set: function (t, p, v) { state[p] = v; log.push(['=', p, v]); return true; } });
  return this._ctx;
};
function __esc(s) { return String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;'); }
Elem.prototype.toMarkup = function () {
  if (this.tagName === '#text') return __esc(this._text);
  var a = this.attrs, s = '<' + this.tagName;
  if (this.tagName === 'svg' && !a.xmlns) s += ' xmlns="http://www.w3.org/2000/svg"';
  Object.keys(a).forEach(function (k) { s += ' ' + k + '="' + __esc(a[k]) + '"'; });
  return s + '>' + __esc(this._text) + this.children.map(function (c) { return c.toMarkup(); }).join('') + '</' + this.tagName + '>';
};

var __cssVars = {};
var document = {
  head: new Elem('head'), body: new Elem('body'), documentElement: new Elem('html'),
  createElement: function (t) { return new Elem(t); },
  createElementNS: function (ns, t) { return new Elem(t, ns); },
  getElementById: function (id) { return __byId[id] || null; },
  querySelectorAll: function (sel) { return document.body.querySelectorAll(sel); },
};
var window = { innerWidth: 1500, innerHeight: 1000, devicePixelRatio: 1, addEventListener: function () {}, L: undefined };
function getComputedStyle() { return { getPropertyValue: function (n) { return __cssVars[n] || '#888888'; } }; }
function Image() { return new Elem('img'); }
function Blob(parts) { this.parts = parts; }
var URL = { createObjectURL: function () { return 'blob:stub'; } };
var __base = 'http://127.0.0.1:8765', __requests = [];
function fetch(url, opts) {
  var method = (opts && opts.method) || 'GET', body = (opts && opts.body) || '';
  __requests.push(method + ' ' + url);
  var text = host.http(method, __base + url, body);
  return Promise.resolve({ ok: text.length > 0, status: text.length ? 200 : 0,
    json: function () { return Promise.resolve(JSON.parse(text)); } });
}
/* the elements of index.html that carry an id, and the :root colours of style.css */
function __loadPage(htmlPath, cssPath) {
  var html = host.readFile(htmlPath), re = /<([a-z0-9]+)([^>]*\sid="([\w-]+)"[^>]*)>/g, m;
  while ((m = re.exec(html))) {
    var e = new Elem(m[1]); e.setAttribute('id', m[3]);
    var am, ar = /\s([\w-]+)(?:="([^"]*)")?/g;
    while ((am = ar.exec(m[2]))) if (am[1] !== 'id') e.setAttribute(am[1], am[2] === undefined ? '' : am[2]);
    document.body.append(e);
  }
  var css = host.readFile(cssPath), root = /:root\s*\{([^}]*)\}/.exec(css)[1], vr = /(--[\w-]+)\s*:\s*([^;]+);/g, v;
  while ((v = vr.exec(root))) __cssVars[v[1]] = v[2].trim();
}
