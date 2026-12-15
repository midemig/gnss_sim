"""Mesh and point cloud readers (OBJ, STL ascii/binary, PLY ascii/binary_little_endian, PCD binary/ascii).
Pure numpy: no dependency on open3d/trimesh so that the core can be used where those are not available."""
import struct

import numpy as np


def read_obj(path, by_group=False):
    """-> (vertices, faces) or, by_group, {group/object name: (vertices, faces)} (shared vertex array).
    Polygons are fan-triangulated."""
    V = []
    F = {}
    cur = ''
    with open(path, 'r', errors='replace') as fh:
        for line in fh:
            if line.startswith('v '):
                V.append([float(x) for x in line.split()[1:4]])
            elif line.startswith('f '):
                idx = [int(tok.split('/')[0]) for tok in line.split()[1:]]
                idx = [i - 1 if i > 0 else len(V) + i for i in idx]
                lst = F.setdefault(cur, [])
                for k in range(1, len(idx) - 1):
                    lst.append([idx[0], idx[k], idx[k + 1]])
            elif line.startswith(('g ', 'o ')) and by_group:
                cur = line.split(maxsplit=1)[1].strip() if len(line.split()) > 1 else ''
    V = np.array(V, float).reshape(-1, 3)
    if by_group:
        return {k: (V, np.array(f, np.int64)) for k, f in F.items()}
    f = [x for v in F.values() for x in v]
    return V, np.array(f, np.int64).reshape(-1, 3)


def read_stl(path):
    with open(path, 'rb') as fh:
        data = fh.read()
    if len(data) >= 84:
        n = struct.unpack('<I', data[80:84])[0]
        if 84 + 50 * n == len(data):
            rec = np.frombuffer(data[84:], dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
            tri = rec['v'].astype(float)
            return tri.reshape(-1, 3), np.arange(3 * n).reshape(-1, 3)
    pts = [[float(x) for x in ln.split()[1:4]] for ln in data.decode(errors='replace').splitlines()
           if ln.strip().startswith('vertex')]
    v = np.array(pts, float).reshape(-1, 3)
    return v, np.arange(len(v)).reshape(-1, 3)


_PLY_TYPES = {'char': 'i1', 'uchar': 'u1', 'short': 'i2', 'ushort': 'u2', 'int': 'i4', 'uint': 'u4',
              'float': 'f4', 'double': 'f8', 'int8': 'i1', 'uint8': 'u1', 'int16': 'i2', 'uint16': 'u2',
              'int32': 'i4', 'uint32': 'u4', 'float32': 'f4', 'float64': 'f8'}


def read_ply(path):
    """-> (vertices, faces) (faces empty for a point cloud). Supports ascii and binary_little_endian."""
    with open(path, 'rb') as fh:
        header = []
        while True:
            ln = fh.readline().decode().strip()
            header.append(ln)
            if ln == 'end_header':
                break
        body = fh.read()
    fmt = [h.split()[1] for h in header if h.startswith('format')][0]
    elements = []
    for h in header:
        p = h.split()
        if p[0] == 'element':
            elements.append([p[1], int(p[2]), []])
        elif p[0] == 'property':
            elements[-1][2].append(p[1:])
    V = np.zeros((0, 3))
    F = []
    if fmt == 'ascii':
        rows = body.decode().split('\n')
        r = 0
        for name, n, props in elements:
            if name == 'vertex':
                names = [p[-1] for p in props]
                a = np.array([rows[r + i].split()[:len(names)] for i in range(n)], float)
                V = a[:, [names.index('x'), names.index('y'), names.index('z')]]
            elif name == 'face':
                for i in range(n):
                    idx = [int(x) for x in rows[r + i].split()]
                    poly = idx[1:1 + idx[0]]
                    F += [[poly[0], poly[k], poly[k + 1]] for k in range(1, len(poly) - 1)]
            r += n
        return V, np.array(F, np.int64).reshape(-1, 3)
    if fmt != 'binary_little_endian':
        raise ValueError('PLY format %s not supported' % fmt)
    off = 0
    for name, n, props in elements:
        if all(p[0] != 'list' for p in props):
            dt = np.dtype([(p[-1], '<' + _PLY_TYPES[p[0]]) for p in props])
            a = np.frombuffer(body, dtype=dt, count=n, offset=off)
            off += dt.itemsize * n
            if name == 'vertex':
                V = np.c_[a['x'], a['y'], a['z']].astype(float)
        else:
            for _ in range(n):
                for p in props:
                    if p[0] == 'list':
                        ct, it = '<' + _PLY_TYPES[p[1]], '<' + _PLY_TYPES[p[2]]
                        k = int(np.frombuffer(body, ct, 1, off)[0])
                        off += np.dtype(ct).itemsize
                        poly = np.frombuffer(body, it, k, off)
                        off += np.dtype(it).itemsize * k
                        if name == 'face' and p[-1] in ('vertex_indices', 'vertex_index'):
                            F += [[poly[0], poly[j], poly[j + 1]] for j in range(1, k - 1)]
                    else:
                        off += np.dtype('<' + _PLY_TYPES[p[0]]).itemsize
    return V, np.array(F, np.int64).reshape(-1, 3)


def read_mesh(path):
    p = str(path).lower()
    if p.endswith('.obj'):
        return read_obj(path)
    if p.endswith('.stl'):
        return read_stl(path)
    if p.endswith('.ply'):
        return read_ply(path)
    raise ValueError('unsupported mesh format: %s' % path)


def read_pcd(path):
    """xyz of a PCD file (binary or ascii, float fields x y z first or anywhere)."""
    with open(path, 'rb') as fh:
        hdr = {}
        while True:
            ln = fh.readline().decode().strip()
            k, *v = ln.split()
            hdr[k] = v
            if k == 'DATA':
                break
        body = fh.read()
    fields, size, typ = hdr['FIELDS'], [int(s) for s in hdr['SIZE']], hdr['TYPE']
    count = [int(c) for c in hdr.get('COUNT', ['1'] * len(fields))]
    n = int(hdr['POINTS'][0])
    if hdr['DATA'][0] == 'ascii':
        a = np.loadtxt(body.decode().splitlines(), ndmin=2)
        return a[:, [fields.index('x'), fields.index('y'), fields.index('z')]]
    dt = np.dtype([(f, '<' + {'F': 'f', 'I': 'i', 'U': 'u'}[t] + str(s), (c,) if c > 1 else ())
                   for f, s, t, c in zip(fields, size, typ, count)])
    a = np.frombuffer(body, dtype=dt, count=n)
    return np.c_[a['x'], a['y'], a['z']].astype(float)


def write_ply(path, vertices, faces, face_values=None):
    """binary PLY; face_values (int) stored as a per-face 'material' property."""
    v = np.asarray(vertices, '<f4')
    f = np.asarray(faces, '<i4')
    hdr = ['ply', 'format binary_little_endian 1.0', 'element vertex %d' % len(v),
           'property float x', 'property float y', 'property float z', 'element face %d' % len(f),
           'property list uchar int vertex_indices']
    if face_values is not None:
        hdr.append('property int material')
    hdr.append('end_header')
    dt = [('n', 'u1'), ('i', '<i4', 3)] + ([('m', '<i4')] if face_values is not None else [])
    rec = np.zeros(len(f), dtype=dt)
    rec['n'] = 3
    rec['i'] = f
    if face_values is not None:
        rec['m'] = face_values
    with open(path, 'wb') as fh:
        fh.write(('\n'.join(hdr) + '\n').encode())
        fh.write(v.tobytes())
        fh.write(rec.tobytes())


def read_dae(path):
    """Minimal COLLADA 1.4 reader: <triangles>/<polylist> of every geometry instanced in the visual scene, with
    the node <matrix> transforms. -> {material symbol: (vertices, faces)}. Units: <unit meter> is applied."""
    import xml.etree.ElementTree as ET
    root = ET.parse(path).getroot()
    ns = {'c': root.tag[1:root.tag.index('}')]} if root.tag.startswith('{') else {'c': ''}
    q = (lambda t: '{%s}%s' % (ns['c'], t)) if ns['c'] else (lambda t: t)
    unit = root.find('%s/%s' % (q('asset'), q('unit')))
    scale = float(unit.get('meter', 1.0)) if unit is not None else 1.0
    geoms = {}
    for g in root.iter(q('geometry')):
        mesh = g.find(q('mesh'))
        if mesh is None:
            continue
        src = {}
        for s in mesh.findall(q('source')):
            fa = s.find(q('float_array'))
            acc = s.find('%s/%s' % (q('technique_common'), q('accessor')))
            stride = int(acc.get('stride', 3)) if acc is not None else 3
            src[s.get('id')] = np.array(fa.text.split(), float).reshape(-1, stride)
        verts = mesh.find(q('vertices'))
        vid = verts.get('id')
        pos_src = [i.get('source')[1:] for i in verts.findall(q('input')) if i.get('semantic') == 'POSITION'][0]
        parts = []
        for tag in ('triangles', 'polylist'):
            for tr in mesh.findall(q(tag)):
                pe = tr.find(q('p'))
                if pe is None or not (pe.text or '').strip():
                    continue
                inputs = tr.findall(q('input'))
                stride = max(int(i.get('offset', 0)) for i in inputs) + 1
                voff = [int(i.get('offset', 0)) for i in inputs if i.get('source')[1:] == vid][0]
                p = np.array(pe.text.split(), np.int64).reshape(-1, stride)[:, voff]
                if tag == 'polylist':
                    vc = np.array(tr.find(q('vcount')).text.split(), int)
                    f, k = [], 0
                    for n in vc:
                        f += [[p[k], p[k + j], p[k + j + 1]] for j in range(1, n - 1)]
                        k += n
                    faces = np.array(f, np.int64).reshape(-1, 3)
                else:
                    faces = p.reshape(-1, 3)
                parts.append((tr.get('material', ''), faces))
        geoms[g.get('id')] = (src[pos_src][:, :3], parts)
    out = {}

    def walk(node, T):
        m = node.find(q('matrix'))
        if m is not None:
            T = T @ np.array(m.text.split(), float).reshape(4, 4)
        for ig in node.findall(q('instance_geometry')):
            gid = ig.get('url')[1:]
            if gid not in geoms:
                continue
            V, parts = geoms[gid]
            Vt = V @ T[:3, :3].T + T[:3, 3]
            for mat, faces in parts:
                pv, pf = out.get(mat, (np.zeros((0, 3)), np.zeros((0, 3), np.int64)))
                out[mat] = (np.r_[pv, Vt], np.r_[pf, faces + len(pv)])
        for ch in node.findall(q('node')):
            walk(ch, T)

    for vs in root.iter(q('visual_scene')):
        for nd in vs.findall(q('node')):
            walk(nd, np.eye(4))
    return {k: (v * scale, f) for k, (v, f) in out.items()}
