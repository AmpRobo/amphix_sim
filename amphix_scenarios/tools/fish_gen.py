#!/usr/bin/env python3
"""Generate the fish model used by the fish schools: a small silver fish, 0.25 m long.

usage (from amphix_scenarios/):
  python3 tools/fish_gen.py <data_dir>

Writes <data_dir>/fish/fish.obj and <data_dir>/fish/fish.png.

The mesh is in the frame required by <fish_school>: nose along +X, right side along +Y,
belly along +Z, origin in the middle of the body, metres. It is low-poly on purpose,
because every fish of a school is drawn separately.
"""
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

OUT = os.path.join(sys.argv[1], 'fish')

LENGTH = 0.25
SEGMENTS = 12       # vertices around the body
FIN_HALF_T = 0.002  # half thickness of the fins, fraction of the length

# Body profile: distance from the nose, half height, half width, height of the
# centreline (up); all as fractions of the length
PROFILE = np.array([
    (0.015, 0.014, 0.010, -0.004),
    (0.050, 0.036, 0.024, -0.002),
    (0.120, 0.066, 0.038, 0.000),
    (0.220, 0.092, 0.050, 0.000),
    (0.350, 0.106, 0.054, 0.000),
    (0.480, 0.098, 0.048, 0.000),
    (0.610, 0.074, 0.035, 0.002),
    (0.720, 0.045, 0.021, 0.004),
    (0.800, 0.028, 0.011, 0.004),
    (0.850, 0.026, 0.005, 0.004),
])
NOSE = (0.0, -0.004)
SPAN = 0.115        # half height covered by the body part of the texture

# Fins as strips between a root and a tip line: (distance from the nose, height)
TAIL = [((0.835, 0.030), (0.985, 0.135)), ((0.850, 0.018), (0.995, 0.120)),
        ((0.855, 0.004), (0.910, 0.004)),
        ((0.850, -0.010), (0.995, -0.112)), ((0.835, -0.022), (0.985, -0.127))]
DORSAL = [((0.340, 0.100), (0.385, 0.165)), ((0.430, 0.098), (0.470, 0.140)), ((0.520, 0.088), (0.560, 0.108))]
ANAL = [((0.600, -0.070), (0.640, -0.110)), ((0.660, -0.056), (0.700, -0.082)), ((0.720, -0.036), (0.745, -0.050))]
PECTORAL = [((0.235, -0.030), (0.350, -0.075)), ((0.240, -0.045), (0.325, -0.095))]
PECTORAL_ROOT_Y, PECTORAL_TIP_Y = 0.047, 0.095

# Texture: the body in the top part (seen from the side, nose on the left), fins at the bottom
TEX_W, TEX_H = 512, 256
BODY_ROWS = 208


def to_model(s, y, up):
    return np.array([(0.5 - s) * LENGTH, y * LENGTH, -up * LENGTH])


def body_uv(s, up):
    row = (1.0 - (up / SPAN + 1.0) / 2.0) * (BODY_ROWS - 1)
    return s, 1.0 - row / TEX_H


def fin_uv(s, t):
    row = BODY_ROWS + 6 + t * (TEX_H - BODY_ROWS - 12)
    return s, 1.0 - row / TEX_H


class Mesh:
    def __init__(self):
        self.V, self.N, self.UV, self.F = [], [], [], []

    def add(self, v, n, uv, f):
        base = len(self.V)
        self.V.extend(v)
        self.N.extend(n)
        self.UV.extend(uv)
        self.F.extend([tuple(i + base for i in t) for t in f])


def body(m):
    v, uv, f = [to_model(NOSE[0], 0.0, NOSE[1])], [body_uv(*NOSE)], []
    for s, h, w, c in PROFILE:
        for k in range(SEGMENTS):
            a = 2 * np.pi * k / SEGMENTS
            up = c + h * np.cos(a)
            v.append(to_model(s, w * np.sin(a), up))
            uv.append(body_uv(s, up))
    rings = len(PROFILE)
    ring = lambda r, k: 1 + r * SEGMENTS + k % SEGMENTS
    for k in range(SEGMENTS):
        f.append((0, ring(0, k), ring(0, k + 1)))
        for r in range(rings - 1):
            a, b, c, d = ring(r, k), ring(r, k + 1), ring(r + 1, k + 1), ring(r + 1, k)
            f += [(a, d, c), (a, c, b)]
    for k in range(1, SEGMENTS - 1):  # end cap, hidden by the tail fin
        f.append((ring(rings - 1, 0), ring(rings - 1, k + 1), ring(rings - 1, k)))

    v = np.array(v)
    center = v.mean(axis=0)
    n = np.zeros_like(v)
    for i, t in enumerate(f):
        fn = np.cross(v[t[1]] - v[t[0]], v[t[2]] - v[t[0]])
        mid = v[list(t)].mean(axis=0)
        if fn @ (mid - [mid[0], center[1], center[2]]) < 0:  # make every face point outwards
            f[i], fn = (t[0], t[2], t[1]), -fn
        n[list(t)] += fn
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    m.add(v, n, uv, f)


def fin(m, strip, y_root=0.0, y_tip=0.0):
    """A thin slab, so that the fin is visible from both sides with back-face culling."""
    root = np.array([to_model(s, y_root, up) for (s, up), _ in strip])
    tip = np.array([to_model(s, y_tip, up) for _, (s, up) in strip])
    q = len(strip)
    normal = np.cross(tip[0] - root[0], root[-1] - root[0])
    normal /= np.linalg.norm(normal)
    uv = [fin_uv(a[0], 0.0) for a, _ in strip] + [fin_uv(b[0], 1.0) for _, b in strip]
    offset = normal * FIN_HALF_T * LENGTH
    for side in (1, -1):
        v = np.vstack([root, tip]) + side * offset
        f = []
        for i in range(q - 1):
            for t in ((i, q + i, q + i + 1), (i, q + i + 1, i + 1)):
                fn = np.cross(v[t[1]] - v[t[0]], v[t[2]] - v[t[0]])
                f.append(t if fn @ normal * side > 0 else (t[0], t[2], t[1]))
        m.add(v, [side * normal] * len(v), uv, f)
    # rim
    outline = np.vstack([root, tip[::-1]])
    ouv = uv[:q] + uv[q:][::-1]
    mid = outline.mean(axis=0)
    for i in range(len(outline)):
        j = (i + 1) % len(outline)
        v = np.array([outline[i] + offset, outline[j] + offset, outline[j] - offset, outline[i] - offset])
        fn = np.cross(v[1] - v[0], v[2] - v[0])
        f = [(0, 1, 2), (0, 2, 3)]
        if fn @ (v.mean(axis=0) - mid) < 0:
            fn, f = -fn, [(0, 2, 1), (0, 3, 2)]
        m.add(v, [fn / np.linalg.norm(fn)] * 4, [ouv[i], ouv[j], ouv[j], ouv[i]], f)


def write_obj(m, path):
    with open(path, 'w') as f:
        f.write('# fish.obj: generated by tools/fish_gen.py, nose +X, belly +Z (metres)\n')
        f.write(''.join('v %.5f %.5f %.5f\n' % tuple(v) for v in m.V))
        f.write(''.join('vt %.5f %.5f\n' % tuple(t) for t in m.UV))
        f.write(''.join('vn %.4f %.4f %.4f\n' % tuple(n) for n in m.N))
        f.write(''.join('f %d/%d/%d %d/%d/%d %d/%d/%d\n' % tuple(i + 1 for i in t for _ in range(3)) for t in m.F))
    print(f'  fish.obj: {len(m.V)} vertices, {len(m.F)} triangles')


def write_texture(path):
    g = np.random.default_rng(7)
    # back to belly, sRGB
    rows = np.array([0.0, 0.30, 0.42, 0.50, 0.75, 1.0])
    colours = np.array([(48, 78, 94), (66, 104, 120), (120, 152, 160), (186, 200, 204), (214, 222, 222), (236, 238, 234)])
    t = np.linspace(0, 1, BODY_ROWS)
    img = np.zeros((TEX_H, TEX_W, 3))
    img[:BODY_ROWS] = np.stack([np.interp(t, rows, colours[:, c]) for c in range(3)], axis=1)[:, None, :]
    # scales
    y, x = np.mgrid[0:BODY_ROWS, 0:TEX_W]
    scales = np.sin(x * 0.55 + (y // 6 % 2) * np.pi) * np.sin(y * np.pi / 6)
    img[:BODY_ROWS] *= (1 + 0.06 * scales + 0.03 * g.standard_normal((BODY_ROWS, TEX_W)))[..., None]
    # fins, with rays
    fx = np.arange(TEX_W)
    img[BODY_ROWS:] = np.array([96, 116, 120]) * (1 + 0.15 * np.sin(fx * 0.8))[None, :, None]
    im = Image.fromarray(np.clip(img, 0, 255).astype(np.uint8)).filter(ImageFilter.GaussianBlur(0.6))

    d = ImageDraw.Draw(im)
    px = lambda s, up: (s * TEX_W, (1.0 - (up / SPAN + 1.0) / 2.0) * (BODY_ROWS - 1))
    # gill cover, mouth, eye. One unit of length is TEX_W pixels wide and BODY_ROWS/(2*SPAN) tall.
    ky = BODY_ROWS / (2 * SPAN) / TEX_W
    def ellipse(s, up, r, **kw):
        cx, cy = px(s, up)
        d.ellipse([cx - r, cy - r * ky, cx + r, cy + r * ky], **kw)
    cx, cy = px(0.165, 0.0)
    d.arc([cx - 24, cy - 24 * ky, cx + 14, cy + 20 * ky], -65, 65, fill=(92, 112, 118), width=3)
    d.line([px(0.0, -0.006), px(0.035, -0.014)], fill=(60, 74, 80), width=2)
    ellipse(0.075, 0.016, 8.0, fill=(226, 222, 190))
    ellipse(0.075, 0.016, 5.0, fill=(8, 10, 12))
    im.save(path)
    print(f'  fish.png: {TEX_W} x {TEX_H}')


def main():
    os.makedirs(OUT, exist_ok=True)
    m = Mesh()
    body(m)
    fin(m, TAIL)
    fin(m, DORSAL)
    fin(m, ANAL)
    fin(m, PECTORAL, PECTORAL_ROOT_Y, PECTORAL_TIP_Y)
    fin(m, PECTORAL, -PECTORAL_ROOT_Y, -PECTORAL_TIP_Y)
    write_obj(m, os.path.join(OUT, 'fish.obj'))
    write_texture(os.path.join(OUT, 'fish.png'))


if __name__ == '__main__':
    main()
