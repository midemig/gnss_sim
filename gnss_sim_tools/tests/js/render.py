"""Pictures of what the configurator's page drew in the JavaScript harness (scenario.js -> JSON): the SVG plots are
rasterised with Qt and the recorded canvas calls are replayed with QPainter. They are NOT browser screenshots: no
HTML layout, no CSS, system fonts of this machine.

    QT_QPA_PLATFORM=offscreen python render.py out.json http://127.0.0.1:8765 out_dir
"""
import base64
import json
import os
import re
import sys
import urllib.request

from PyQt6.QtCore import QByteArray, QPointF, QRectF, Qt
from PyQt6.QtGui import QColor, QFont, QGuiApplication, QImage, QPainter, QPainterPath, QPen
from PyQt6.QtSvg import QSvgRenderer


def color(s):
    m = re.match(r'rgba?\(([^)]+)\)', s)
    if m:
        v = [float(x) for x in m.group(1).split(',')]
        return QColor(int(v[0]), int(v[1]), int(v[2]), int(255 * (v[3] if len(v) > 3 else 1)))
    return QColor(s)


def font(s):
    px = float(re.search(r'([\d.]+)px', s).group(1))
    f = QFont('DejaVu Sans')
    f.setPixelSize(max(1, int(round(px))))
    f.setBold(bool(re.match(r'\s*(600|700|bold)', s)))
    return f


def load_image(src, server, cache={}):
    if src not in cache:
        data = base64.b64decode(src.split(',', 1)[1]) if src.startswith('data:') else \
            urllib.request.urlopen(server + src, timeout=120).read()
        cache[src] = QImage.fromData(QByteArray(data))
    return cache[src]


def replay(canvas, server):
    img = QImage(int(canvas['width']), int(canvas['height']), QImage.Format.Format_ARGB32)
    img.fill(QColor('#f0efeb'))
    p = QPainter(img)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    st = dict(fillStyle='#000', strokeStyle='#000', lineWidth=1.0, font='10px sans', dash=[], smooth=True)
    path = QPainterPath()
    for c in canvas['log']:
        op, a = c[0], c[1:]
        if op == '=':
            key = {'imageSmoothingEnabled': 'smooth'}.get(a[0], a[0])
            st[key] = a[1]
        elif op == 'setLineDash':
            st['dash'] = a[0]
        elif op in ('clearRect',):
            pass
        elif op == 'fillRect':
            p.fillRect(QRectF(*a), color(st['fillStyle']))
        elif op == 'fillText':
            p.setFont(font(st['font']))
            p.setPen(color(st['fillStyle']))
            p.drawText(QPointF(a[1], a[2]), str(a[0]))
        elif op == 'drawImage':
            p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, bool(st['smooth']))
            p.drawImage(QRectF(a[1], a[2], a[3], a[4]), load_image(a[0]['image'], server))
        elif op == 'beginPath':
            path = QPainterPath()
        elif op == 'moveTo':
            path.moveTo(a[0], a[1])
        elif op == 'lineTo':
            path.lineTo(a[0], a[1])
        elif op == 'closePath':
            path.closeSubpath()
        elif op == 'arc':
            path.addEllipse(QPointF(a[0], a[1]), a[2], a[2])
        elif op == 'fill':
            p.fillPath(path, color(st['fillStyle']))
        elif op == 'stroke':
            pen = QPen(color(st['strokeStyle']), float(st['lineWidth']))
            if st['dash']:
                pen.setDashPattern([d / max(float(st['lineWidth']), 1e-6) for d in st['dash']])
            p.strokePath(path, pen)
        else:
            raise ValueError('canvas call not replayed: %s' % op)
    p.end()
    return img


def svg_image(markup, scale=2.0):
    r = QSvgRenderer(QByteArray(markup.encode()))
    size = r.viewBoxF().size()
    img = QImage(int(size.width() * scale), int(size.height() * scale), QImage.Format.Format_ARGB32)
    img.fill(QColor('#fcfcfb'))
    p = QPainter(img)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    r.render(p)
    p.end()
    return img


def main(out_json, server, out_dir):
    app = QGuiApplication.instance() or QGuiApplication(sys.argv[:1])
    os.makedirs(out_dir, exist_ok=True)
    d = json.load(open(out_json))
    made = []
    for name, s in d['states'].items():
        parts = [('escena', replay(s['scene_canvas'], server))]
        if s['map_canvas']['log']:
            parts.append(('mapa_sin_conexion', replay(s['map_canvas'], server)))
        for key in ('sky_svg', 'chart_sats_svg', 'chart_err_svg'):
            if s.get(key):
                parts.append((key[:-4], svg_image(s[key])))
        for part, img in parts:
            path = os.path.join(out_dir, '%s_%s.png' % (name, part))
            img.save(path)
            made.append(path)
    del app
    return made


if __name__ == '__main__':
    for f in main(*sys.argv[1:4]):
        print(f)
