#!/usr/bin/env python3
"""Stage 27: merge the static visuals of a generated world into one OBJ mesh per material.

Software rendering on the VM costs per draw call, and tower3 has ~2900 primitive visuals rendered by
7 robot cameras. Grouping static visuals by (material, transparency, visibility flags) leaves ~40
meshes and identical pixels. Collisions, moving models (pc_*, bot_*, slide_*), actors, lights and
cameras are untouched.

  python3 merge_visuals.py IN.sdf OUT.sdf MESH_DIR_LOCAL MESH_DIR_ON_VM
"""
import math, os, sys, xml.etree.ElementTree as ET
import numpy as np

IN, OUT, MD, MDVM = sys.argv[1:5]
os.makedirs(MD, exist_ok=True)
SKIP = ('pc_', 'bot_', 'slide_', 'people_', 'cam_')


def pose6(el):
    p = el.find('pose') if el is not None else None
    if p is None or not (p.text or '').strip():
        return np.zeros(6)
    return np.array([float(v) for v in p.text.split()])


def R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def box_mesh(sx, sy, sz):
    V, N, U, F = [], [], [], []
    hx, hy, hz = sx / 2, sy / 2, sz / 2
    faces = [((1, 0, 0), [(hx, -hy, -hz), (hx, hy, -hz), (hx, hy, hz), (hx, -hy, hz)]),
             ((-1, 0, 0), [(-hx, hy, -hz), (-hx, -hy, -hz), (-hx, -hy, hz), (-hx, hy, hz)]),
             ((0, 1, 0), [(hx, hy, -hz), (-hx, hy, -hz), (-hx, hy, hz), (hx, hy, hz)]),
             ((0, -1, 0), [(-hx, -hy, -hz), (hx, -hy, -hz), (hx, -hy, hz), (-hx, -hy, hz)]),
             ((0, 0, 1), [(-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz)]),
             ((0, 0, -1), [(-hx, hy, -hz), (hx, hy, -hz), (hx, -hy, -hz), (-hx, -hy, -hz)])]
    uv = [(0, 1), (1, 1), (1, 0), (0, 0)]
    for n, q in faces:
        b = len(V)
        V += q; N += [n] * 4; U += uv
        F += [(b, b + 1, b + 2), (b, b + 2, b + 3)]
    return V, N, U, F


def cyl_mesh(r, h, seg=18):
    V, N, U, F = [], [], [], []
    for i in range(seg + 1):
        a = 2 * math.pi * i / seg; c, s = math.cos(a), math.sin(a)
        V += [(r * c, r * s, -h / 2), (r * c, r * s, h / 2)]; N += [(c, s, 0)] * 2; U += [(i / seg, 1), (i / seg, 0)]
    for i in range(seg):
        b = 2 * i; F += [(b, b + 2, b + 3), (b, b + 3, b + 1)]
    for zs, nz in ((h / 2, 1), (-h / 2, -1)):
        c0 = len(V); V.append((0, 0, zs)); N.append((0, 0, nz)); U.append((0.5, 0.5))
        for i in range(seg + 1):
            a = 2 * math.pi * i / seg
            V.append((r * math.cos(a), r * math.sin(a), zs)); N.append((0, 0, nz)); U.append((0.5 + 0.5 * math.cos(a), 0.5 + 0.5 * math.sin(a)))
        for i in range(seg):
            F.append((c0, c0 + 1 + i, c0 + 2 + i) if nz > 0 else (c0, c0 + 2 + i, c0 + 1 + i))
    return V, N, U, F


def sph_mesh(r, st=10, sl=16):
    V, N, U, F = [], [], [], []
    for i in range(st + 1):
        th = math.pi * i / st
        for j in range(sl + 1):
            ph = 2 * math.pi * j / sl
            n = (math.sin(th) * math.cos(ph), math.sin(th) * math.sin(ph), math.cos(th))
            V.append(tuple(r * c for c in n)); N.append(n); U.append((j / sl, i / st))
    for i in range(st):
        for j in range(sl):
            a = i * (sl + 1) + j; b = a + sl + 1
            F += [(a, b, a + 1), (a + 1, b, b + 1)]
    return V, N, U, F


tree = ET.parse(IN); root = tree.getroot(); world = root.find('world')
groups = {}                                    # key -> dict(mat=Element, transp, flags, cast, V,N,U,F)
n_in = 0
for m in list(world.findall('model')):
    if m.get('name', '').startswith(SKIP):
        continue
    mp = pose6(m)
    for ln in m.findall('link'):
        lp = pose6(ln)
        for v in list(ln.findall('visual')):
            g = v.find('geometry'); mat = v.find('material')
            kind = g[0].tag
            if kind not in ('box', 'cylinder', 'sphere'):
                continue
            if kind == 'box':
                V, N, U, F = box_mesh(*[float(x) for x in g[0].find('size').text.split()])
            elif kind == 'cylinder':
                V, N, U, F = cyl_mesh(float(g[0].find('radius').text), float(g[0].find('length').text))
            else:
                V, N, U, F = sph_mesh(float(g[0].find('radius').text))
            vp = pose6(v)
            Rm = R(*mp[3:]) @ R(*lp[3:]) @ R(*vp[3:])
            t = mp[:3] + R(*mp[3:]) @ (lp[:3] + R(*lp[3:]) @ vp[:3])
            V = (np.array(V) @ Rm.T) + t; N = np.array(N) @ Rm.T
            tr = v.find('transparency'); fl = v.find('visibility_flags'); cs = v.find('cast_shadows')
            mat_s = ET.tostring(mat, encoding='unicode') if mat is not None else ''
            key = (mat_s, tr.text if tr is not None else '', fl.text if fl is not None else '', cs.text if cs is not None else '')
            G = groups.setdefault(key, dict(mat=mat, V=[], N=[], U=[], F=[], n=0))
            b = len(G['V'])
            G['V'] += V.tolist(); G['N'] += N.tolist(); G['U'] += list(U); G['F'] += [(a + b, c + b, d + b) for a, c, d in F]
            ln.remove(v); n_in += 1

merged = ET.SubElement(world, 'model', name='merged_static')
ET.SubElement(merged, 'static').text = 'true'
link = ET.SubElement(merged, 'link', name='link')
for i, (key, G) in enumerate(groups.items()):
    fn = f'm{i:03d}.obj'
    with open(os.path.join(MD, fn), 'w') as f:
        f.write(''.join(f'v {x:.4f} {y:.4f} {z:.4f}\n' for x, y, z in G['V']))
        f.write(''.join(f'vt {u:.4f} {1 - w:.4f}\n' for u, w in G['U']))
        f.write(''.join(f'vn {x:.4f} {y:.4f} {z:.4f}\n' for x, y, z in G['N']))
        f.write(''.join(f'f {a + 1}/{a + 1}/{a + 1} {b + 1}/{b + 1}/{b + 1} {c + 1}/{c + 1}/{c + 1}\n' for a, b, c in G['F']))
    v = ET.SubElement(link, 'visual', name=f'mv{i:03d}')
    g = ET.SubElement(ET.SubElement(v, 'geometry'), 'mesh'); ET.SubElement(g, 'uri').text = f'{MDVM}/{fn}'
    if G['mat'] is not None:
        v.append(G['mat'])
    mat_s, tr, fl, cs = key
    if tr:
        ET.SubElement(v, 'transparency').text = tr
    if fl:
        ET.SubElement(v, 'visibility_flags').text = fl
    if cs:
        ET.SubElement(v, 'cast_shadows').text = cs
# drop links/models left with nothing
for m in list(world.findall('model')):
    for ln in m.findall('link'):
        if len(list(ln)) == 0:
            m.remove(ln)
    if m.find('link') is None:
        world.remove(m)
tree.write(OUT, xml_declaration=True, encoding='unicode')
print(f'{n_in} visuals -> {len(groups)} meshes; {sum(len(G["F"]) for G in groups.values())} triangles')
