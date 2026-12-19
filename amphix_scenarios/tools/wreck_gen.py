#!/usr/bin/env python3
"""Generate the wreck site of asr_sdm_wreck.scn: a 12 m steel fishing boat lying on a
sandy seabed 15 m deep, listed 18 deg to port and half buried, with a hull breach,
a collapsed deck, a broken wheelhouse, a fallen mast and scattered debris.

usage (from amphix_scenarios/):
  python3 tools/wreck_gen.py <data_dir>

Writes, under <data_dir>/wreck/:
  meshes/*.obj        one mesh per look, used as both the visual and the physical mesh
  textures/*.jpg      procedural albedo textures (non-repeating on the wreck itself)
  ground_truth/       the same geometry as PLY files, and site.json (layout, poses)

Every vertex is in the world NED frame (x north, y east, z down, metres), so the scene
places each mesh with an identity transform and the meshes are the ground truth for
evaluating a 3D reconstruction. All randomness is seeded: every run gives the same output.
"""
import json
import math
import os
import sys
import zlib

import numpy as np
from PIL import Image, ImageDraw
from scipy.interpolate import RegularGridInterpolator
from scipy.ndimage import zoom

OUT = os.path.join(sys.argv[1], 'wreck')

# ---------------------------------------------------------------- site layout
SEABED_DEPTH = 15.0   # NED z of the nominal seabed level
SEABED_HALF = 30.0    # seabed mesh spans +-30 m around the wreck
SEABED_STEP = 0.25
PLANE_DROP = 0.55     # infinite plane below the nominal seabed, past the mesh edge

# Ship frame S: x forward from the transom (x=0) to the stem (x=L), y to port, z up
# from the baseline. Site frame W: x north, y west, z up, origin on the nominal seabed
# above the world origin; NED = (x, -y, SEABED_DEPTH - z).
L, BEAM = 12.0, 4.0
PLATE = 0.06          # hull plate thickness
BULWARK = 0.55        # bulwark height above the deck at side
CAMBER = 0.10         # deck camber at the centreline
WL = 1.15             # painted waterline above the baseline
ROLL, PITCH, YAW = -18.0, 2.5, 0.0   # deg: list to port, bow down, bow pointing north
SINK = 0.75           # midship keel below the nominal seabed
CABIN_X = (2.1, 4.5)  # wheelhouse, ship frame
CABIN_Y = 1.15
CABIN_H = 2.1

# Where asr_sdm_wreck.scn spawns the robot (site frame): off the starboard side,
# facing the hull breach. Debris keeps clear of it.
SPAWN_W = np.array([1.6, -4.6])


def R(name):
    """A generator seeded by name, so that changing one part leaves the others alone."""
    return np.random.default_rng(zlib.crc32(name.encode()))


# ---------------------------------------------------------------- transforms
def rot(axis, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    T = np.eye(4)
    i, j = {'x': (1, 2), 'y': (2, 0), 'z': (0, 1)}[axis]
    T[i, i], T[i, j], T[j, i], T[j, j] = c, -s, s, c
    return T


def trans(x, y, z):
    T = np.eye(4)
    T[:3, 3] = (x, y, z)
    return T


T_SHIP = trans(0, 0, -SINK) @ rot('z', YAW) @ rot('y', PITCH) @ rot('x', ROLL) @ trans(-L / 2, 0, 0)
W_TO_NED = np.diag([1.0, -1.0, -1.0, 1.0])  # a rotation (pi about x); depth added after
W_TO_NED[2, 3] = SEABED_DEPTH


def apply(T, p):
    p = np.asarray(p, float)
    return p @ T[:3, :3].T + T[:3, 3]


def frame(z_axis, origin):
    """Transform whose +Z is z_axis, placed at origin."""
    z = np.asarray(z_axis, float)
    z = z / np.linalg.norm(z)
    a = np.array([1.0, 0, 0]) if abs(z[0]) < 0.9 else np.array([0, 1.0, 0])
    x = np.cross(a, z)
    x /= np.linalg.norm(x)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, np.cross(z, x), z, origin
    return T


# ---------------------------------------------------------------- meshes
def vertex_normals(V, F):
    fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    N = np.zeros_like(V)
    for k in range(3):
        np.add.at(N, F[:, k], fn)
    return N / np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-12)


class Mesh:
    def __init__(self, V, F, N=None, UV=None):
        self.V = np.asarray(V, float).reshape(-1, 3)
        self.F = np.asarray(F, np.int64).reshape(-1, 3)
        self.N = vertex_normals(self.V, self.F) if N is None else np.asarray(N, float).reshape(-1, 3)
        self.UV = np.zeros((len(self.V), 2)) if UV is None else np.asarray(UV, float).reshape(-1, 2)

    def transform(self, T):
        return Mesh(apply(T, self.V), self.F, self.N @ T[:3, :3].T, self.UV)

    def uv_map(self, scale, offset=(0.0, 0.0)):
        """Texture coordinates from the metric ones: (uv + offset) / scale."""
        return Mesh(self.V, self.F, self.N, (self.UV + offset) / np.asarray(scale, float))


def merge(meshes):
    off, F = 0, []
    for m in meshes:
        F.append(m.F + off)
        off += len(m.V)
    return Mesh(np.vstack([m.V for m in meshes]), np.vstack(F),
                np.vstack([m.N for m in meshes]), np.vstack([m.UV for m in meshes]))


def quads_to_mesh(V, N, UV, quads):
    q = np.asarray(quads)
    return Mesh(V, np.vstack([q[:, [0, 1, 2]], q[:, [0, 2, 3]]]), N, UV)


def grid_normals(P, inside):
    N = np.cross(np.gradient(P, axis=0), np.gradient(P, axis=1))
    N /= np.maximum(np.linalg.norm(N, axis=-1, keepdims=True), 1e-12)
    flip = np.sum(N * (P - inside)) < 0
    return (-N if flip else N), flip


def grid_shell(P, keep, thick, UV, inside, clamp=None, UV_inner=None):
    """A plate of the given thickness from a grid of outer-surface points P (nu+1, nv+1, 3).

    keep (nu, nv) says which cells exist; holes and the grid border get rims that close
    the plate. The outer side is the one facing away from `inside`. UV_inner, if given,
    maps the inner side (default: the same as the outer side)."""
    nu, nv = keep.shape
    N, flip = grid_normals(P, inside)
    Pin = P - thick * N
    if clamp is not None:
        Pin = clamp(P, Pin)
    gi = np.arange((nu + 1) * (nv + 1)).reshape(nu + 1, nv + 1)
    ii, jj = np.nonzero(keep)
    a, b, c, d = gi[ii, jj], gi[ii + 1, jj], gi[ii + 1, jj + 1], gi[ii, jj + 1]
    outer = np.vstack([np.stack([a, b, c], 1), np.stack([a, c, d], 1)])
    if flip:
        outer = outer[:, ::-1]
    n_p = (nu + 1) * (nv + 1)
    inner = outer[:, ::-1] + n_p
    Pf, Pif, UVf, Nf = P.reshape(-1, 3), Pin.reshape(-1, 3), UV.reshape(-1, 2), N.reshape(-1, 3)
    UVi = UVf if UV_inner is None else UV_inner.reshape(-1, 2)
    parts = [Mesh(np.vstack([Pf, Pif]), np.vstack([outer, inner]), np.vstack([Nf, -Nf]), np.vstack([UVf, UVi]))]

    kp = np.pad(keep, 1)
    cen = 0.25 * (P[:-1, :-1] + P[1:, :-1] + P[:-1, 1:] + P[1:, 1:])
    for di, dj, e0, e1 in ((-1, 0, (0, 0), (0, 1)), (1, 0, (1, 0), (1, 1)),
                           (0, -1, (0, 0), (1, 0)), (0, 1, (0, 1), (1, 1))):
        sel = ~kp[1 + ii + di, 1 + jj + dj]
        i_, j_ = ii[sel], jj[sel]
        if len(i_) == 0:
            continue
        p, q = gi[i_ + e0[0], j_ + e0[1]], gi[i_ + e1[0], j_ + e1[1]]
        A, B, C, D = Pf[p], Pf[q], Pif[q], Pif[p]
        n = np.cross(B - A, D - A)
        rev = np.sum(n * (0.5 * (A + B) - cen[i_, j_]), axis=1) < 0
        A2, B2, C2, D2 = (np.where(rev[:, None], X, Y) for X, Y in ((A, A), (D, B), (C, C), (B, D)))
        n = np.cross(B2 - A2, D2 - A2)
        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
        uvA, uvB = UVf[p], UVf[q]
        uv = [uvA, np.where(rev[:, None], uvA, uvB), uvB, np.where(rev[:, None], uvB, uvA)]
        k = len(A2)
        V = np.stack([A2, B2, C2, D2], 1).reshape(-1, 3)
        Nn = np.repeat(n, 4, axis=0)
        UVr = np.stack(uv, 1).reshape(-1, 2)
        base = np.arange(k)[:, None] * 4 + np.arange(4)
        parts.append(quads_to_mesh(V, Nn, UVr, base))
    return merge(parts)


def plate(origin, ax_a, ax_b, size_a, size_b, cell, thick, inside, holes=(), uv=None, disp=None):
    """Planar plate spanned by unit axes a, b from origin; holes are (a0, a1, b0, b1) in metres.
    uv(a, b) gives texture coordinates; disp(a, b) an offset along the plate normal."""
    na, nb = int(round(size_a / cell)), int(round(size_b / cell))
    A, B = np.meshgrid(np.linspace(0, size_a, na + 1), np.linspace(0, size_b, nb + 1), indexing='ij')
    P = np.asarray(origin) + A[..., None] * np.asarray(ax_a) + B[..., None] * np.asarray(ax_b)
    if disp is not None:
        n = np.cross(ax_a, ax_b)
        if np.dot(n, np.asarray(origin) - inside) < 0:
            n = -n
        P = P + disp(A, B)[..., None] * n
    ca, cb = 0.5 * (A[:-1, :-1] + A[1:, 1:]), 0.5 * (B[:-1, :-1] + B[1:, 1:])
    keep = np.ones((na, nb), bool)
    for a0, a1, b0, b1 in holes:
        keep &= ~((ca > a0) & (ca < a1) & (cb > b0) & (cb < b1))
    UV = np.stack(uv(A, B), -1) if uv is not None else np.stack([A, B], -1)
    return grid_shell(P, keep, thick, UV, inside), keep


def box(dims, T=np.eye(4)):
    """Box centred at the origin of T, with flat normals and metric UVs on each face."""
    h = np.asarray(dims, float) / 2
    V, N, UV, Q = [], [], [], []
    for n, a, b in (((1, 0, 0), (0, 1, 0), (0, 0, 1)), ((-1, 0, 0), (0, -1, 0), (0, 0, 1)),
                    ((0, 1, 0), (-1, 0, 0), (0, 0, 1)), ((0, -1, 0), (1, 0, 0), (0, 0, 1)),
                    ((0, 0, 1), (1, 0, 0), (0, 1, 0)), ((0, 0, -1), (1, 0, 0), (0, -1, 0))):
        n, a, b = (np.array(v, float) for v in (n, a, b))
        c, ha, hb = n * h, a * np.abs(a @ h), b * np.abs(b @ h)
        la, lb = 2 * np.abs(a @ h), 2 * np.abs(b @ h)
        k = len(V)
        V += [c - ha - hb, c + ha - hb, c + ha + hb, c - ha + hb]
        UV += [(0, 0), (la, 0), (la, lb), (0, lb)]
        N += [n] * 4
        Q.append((k, k + 1, k + 2, k + 3))
    return quads_to_mesh(V, N, UV, Q).transform(T)


def cylinder(r, h, T=np.eye(4), n=24, caps=True, jag=None, r_top=None):
    """Cylinder along +Z from z=0 to z=h; jag (n,) offsets the top ring (a broken end)."""
    r_top = r if r_top is None else r_top
    t = np.linspace(0, 2 * np.pi, n + 1)
    ct, st = np.cos(t), np.sin(t)
    top = h + (np.append(jag, jag[0]) if jag is not None else 0.0)
    V = np.vstack([np.stack([r * ct, r * st, np.zeros_like(t)], 1),
                   np.stack([r_top * ct, r_top * st, top * np.ones_like(t)], 1)])
    slope = (r - r_top) / h
    Nr = np.stack([ct, st, slope * np.ones_like(t)], 1)
    Nr /= np.linalg.norm(Nr, axis=1, keepdims=True)
    UV = np.vstack([np.stack([t * r, np.zeros_like(t)], 1), np.stack([t * r, top * np.ones_like(t)], 1)])
    k = np.arange(n)
    parts = [quads_to_mesh(V, np.vstack([Nr, Nr]), UV, np.stack([k, k + 1, n + 2 + k, n + 1 + k], 1))]
    if caps:
        for z, rr, sgn in ((0.0, r, -1), (None, r_top, 1)):
            zz = (top[:-1] if jag is not None else np.full(n, h)) if z is None else np.zeros(n)
            ring = np.stack([rr * ct[:-1], rr * st[:-1], zz], 1)
            Vc = np.vstack([ring, [[0, 0, zz.mean()]]])
            Fc = np.stack([k, (k + 1) % n, np.full(n, n)], 1)
            if sgn < 0:
                Fc = Fc[:, ::-1]
            parts.append(Mesh(Vc, Fc, None, Vc[:, :2]))
    return merge(parts).transform(T)


def cylinder_between(p0, p1, r, **kw):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    return cylinder(r, np.linalg.norm(p1 - p0), frame(p1 - p0, p0), **kw)


def torus(R_, r, T=np.eye(4), n1=32, n2=12):
    a, b = np.meshgrid(np.linspace(0, 2 * np.pi, n1 + 1), np.linspace(0, 2 * np.pi, n2 + 1), indexing='ij')
    c = np.stack([np.cos(a), np.sin(a), np.zeros_like(a)], -1)
    N = np.cos(b)[..., None] * c + np.sin(b)[..., None] * np.array([0, 0, 1.0])
    P = R_ * c + r * N
    UV = np.stack([a * R_, b * r], -1)
    gi = np.arange((n1 + 1) * (n2 + 1)).reshape(n1 + 1, n2 + 1)
    q = np.stack([gi[:-1, :-1], gi[1:, :-1], gi[1:, 1:], gi[:-1, 1:]], -1).reshape(-1, 4)
    return quads_to_mesh(P.reshape(-1, 3), N.reshape(-1, 3), UV.reshape(-1, 2), q).transform(T)


def sphere(r, T=np.eye(4), n1=24, n2=12):
    a, b = np.meshgrid(np.linspace(0, 2 * np.pi, n1 + 1), np.linspace(0, np.pi, n2 + 1), indexing='ij')
    N = np.stack([np.sin(b) * np.cos(a), np.sin(b) * np.sin(a), np.cos(b)], -1)
    UV = np.stack([a * r, b * r], -1)
    gi = np.arange((n1 + 1) * (n2 + 1)).reshape(n1 + 1, n2 + 1)
    q = np.stack([gi[:-1, :-1], gi[:-1, 1:], gi[1:, 1:], gi[1:, :-1]], -1).reshape(-1, 4)
    return quads_to_mesh((r * N).reshape(-1, 3), N.reshape(-1, 3), UV.reshape(-1, 2), q).transform(T)


def tube_along(pts, r, n=12):
    """Tube of radius r swept along a polyline (closed by flat caps)."""
    pts = np.asarray(pts, float)
    tang = np.gradient(pts, axis=0)
    tang /= np.linalg.norm(tang, axis=1, keepdims=True)
    a = np.array([0, 0, 1.0]) if abs(tang[0, 2]) < 0.9 else np.array([1.0, 0, 0])
    nrm = [np.cross(np.cross(tang[0], a), tang[0])]
    nrm[0] /= np.linalg.norm(nrm[0])
    for t in tang[1:]:
        v = nrm[-1] - (nrm[-1] @ t) * t
        nrm.append(v / np.linalg.norm(v))
    nrm = np.array(nrm)
    bin_ = np.cross(tang, nrm)
    th = np.linspace(0, 2 * np.pi, n + 1)
    N = np.cos(th)[None, :, None] * nrm[:, None] + np.sin(th)[None, :, None] * bin_[:, None]
    P = pts[:, None] + r * N
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))])
    UV = np.stack(np.broadcast_arrays(s[:, None], th[None, :] * r), -1)
    m = len(pts)
    gi = np.arange(m * (n + 1)).reshape(m, n + 1)
    q = np.stack([gi[:-1, :-1], gi[1:, :-1], gi[1:, 1:], gi[:-1, 1:]], -1).reshape(-1, 4)
    parts = [quads_to_mesh(P.reshape(-1, 3), N.reshape(-1, 3), UV.reshape(-1, 2), q)]
    for idx, sgn in ((0, -1), (m - 1, 1)):
        ring = P[idx, :-1]
        Vc = np.vstack([ring, pts[idx]])
        k = np.arange(n)
        Fc = np.stack([k, (k + 1) % n, np.full(n, n)], 1)
        if np.dot(np.cross(ring[1] - ring[0], pts[idx] - ring[0]), tang[idx] * sgn) < 0:
            Fc = Fc[:, ::-1]
        parts.append(Mesh(Vc, Fc, None, Vc[:, :2]))
    return merge(parts)


def icosphere(level):
    t = (1 + 5 ** 0.5) / 2
    V = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t), (0, -1, -t), (0, 1, -t),
         (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    F = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2),
         (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5),
         (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
    V = [np.array(v, float) / np.linalg.norm(v) for v in V]
    for _ in range(level):
        mid, F2 = {}, []

        def m(i, j):
            key = (min(i, j), max(i, j))
            if key not in mid:
                p = V[i] + V[j]
                V.append(p / np.linalg.norm(p))
                mid[key] = len(V) - 1
            return mid[key]
        for a, b, c in F:
            ab, bc, ca = m(a, b), m(b, c), m(c, a)
            F2 += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        F = F2
    return np.array(V), np.array(F)


def rock(radius, seed, T):
    g = R(seed)
    V, F = icosphere(3)
    w = g.normal(size=(9, 3)) * np.linspace(1.5, 6.0, 9)[:, None]
    amp = 0.16 / np.linspace(1.0, 3.0, 9)
    ph = g.uniform(0, 2 * np.pi, 9)
    d = 1 + np.sum(amp * np.sin(V @ w.T + ph), axis=1)
    P = V * d[:, None] * radius * np.array([g.uniform(1.0, 1.4), g.uniform(0.8, 1.1), g.uniform(0.55, 0.8)])
    P[:, 2] = np.maximum(P[:, 2], -0.35 * radius)
    m = Mesh(P, F)
    m.UV = np.stack([P[:, 0] + 0.3 * P[:, 2], P[:, 1] + 0.5 * P[:, 2]], 1)
    return m.transform(T)


# ---------------------------------------------------------------- noise
def noise2(shape, beta=2.0, seed='n', fmin=None, fmax=None, aniso=(1.0, 1.0)):
    """Periodic Gaussian noise (zero mean, unit std) with a power-law spectrum.
    Frequencies are in cycles per image; aniso scales (columns, rows) frequencies, so a
    large column factor gives features stretched along the columns' direction (u)."""
    h, w = shape
    F = np.fft.rfft2(R(seed).standard_normal((h, w)).astype(np.float32))
    fy = np.fft.fftfreq(h).astype(np.float32)[:, None] * h * aniso[1]
    fx = np.fft.rfftfreq(w).astype(np.float32)[None, :] * w * aniso[0]
    f = np.sqrt(fx ** 2 + fy ** 2)
    f[0, 0] = 1.0
    amp = f ** (-beta / 2)
    if fmin:
        amp *= 1 - np.exp(-(f / fmin) ** 2)
    if fmax:
        amp *= np.exp(-(f / fmax) ** 2)
    amp[0, 0] = 0
    n = np.fft.irfft2(F * amp, s=(h, w)).astype(np.float32)
    return (n - n.mean()) / n.std()


def smoothstep(a, b, x):
    t = np.clip((x - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)


def mix(img, color, alpha):
    a = np.clip(alpha, 0, 1)[..., None]
    return img * (1 - a) + np.asarray(color, np.float32) * a


def dots(shape, n, r, seed, wrap=True, weight=None, aspect=(0.6, 1.0)):
    """Mask (0..1) with n random elliptic dots of radius r=(min, max) pixels."""
    h, w = shape
    g = R(seed)
    img = Image.new('L', (w, h), 0)
    dr = ImageDraw.Draw(img)
    xs, ys = g.uniform(0, w, n), g.uniform(0, h, n)
    rs, val = g.uniform(*r, n), g.uniform(0.6, 1.0, n)
    asp = g.uniform(*aspect, n)
    ok = np.ones(n, bool) if weight is None else weight[ys.astype(int), xs.astype(int)] > g.uniform(0, 1, n)
    for x, y, rr, v, a in zip(xs[ok], ys[ok], rs[ok], val[ok], asp[ok]):
        rx, ry = rr, rr * a
        offs = [(0, 0)]
        if wrap:
            ox = [0] + ([-w] if x + rx > w else []) + ([w] if x - rx < 0 else [])
            oy = [0] + ([-h] if y + ry > h else []) + ([h] if y - ry < 0 else [])
            offs = [(i, j) for i in ox for j in oy]
        for i, j in offs:
            dr.ellipse([x + i - rx, y + j - ry, x + i + rx, y + j + ry], fill=int(255 * v))
    return np.asarray(img, np.float32) / 255


def grain(img, seed, amount=0.09):
    """High-frequency luminance grain: the fine texture feature matchers lock onto."""
    g = noise2(img.shape[:2], beta=0.6, seed=seed + '_grain')
    g2 = noise2(img.shape[:2], beta=1.4, seed=seed + '_grain2')
    return img * (1 + amount * np.clip(g, -3, 3) + 0.5 * amount * g2)[..., None]


def save_jpg(img, name):
    path = os.path.join(OUT, 'textures', name)
    Image.fromarray(np.clip(img * 255 + 0.5, 0, 255).astype(np.uint8)).save(path, quality=92)
    print(f'  {name}: {img.shape[1]}x{img.shape[0]}')


# 5x7 bitmap glyphs for the painted names
GLYPHS = {
    'S': ' ### |#   #|#    | ### |    #|#   #| ### ', 'D': '#### |#   #|#   #|#   #|#   #|#   #|#### ',
    '2': ' ### |#   #|    #|   # |  #  | #   |#####', '7': '#####|    #|   # |  #  | #   | #   | #   ',
    '-': '     |     |     |#####|     |     |     ', 'K': '#   #|#  # |# #  |##   |# #  |#  # |#   #',
    'A': ' ### |#   #|#   #|#####|#   #|#   #|#   #', 'I': ' ### |  #  |  #  |  #  |  #  |  #  | ### ',
    'Y': '#   #|#   #| # # |  #  |  #  |  #  |  #  ', 'O': ' ### |#   #|#   #|#   #|#   #|#   #| ### ',
    'M': '#   #|## ##|# # #|# # #|#   #|#   #|#   #', 'R': '#### |#   #|#   #|#### |# #  |#  # |#   #',
    'U': '#   #|#   #|#   #|#   #|#   #|#   #| ### ', ' ': '     |     |     |     |     |     |     ',
}


def text_mask(text, px):
    """Boolean mask of text in block letters, px pixels per glyph cell."""
    cols = []
    for ch in text:
        rows = GLYPHS[ch].split('|')
        cols.append(np.array([[c == '#' for c in row] for row in rows]))
        cols.append(np.zeros((7, 1), bool))
    m = np.hstack(cols[:-1])
    return np.kron(m, np.ones((px, px), bool))


def paste(img, mask, color, row, col, rot180=False):
    if rot180:
        mask = mask[::-1, ::-1]
    h, w = mask.shape
    sub = img[row:row + h, col:col + w]
    sub[mask[:sub.shape[0], :sub.shape[1]]] = color


# ---------------------------------------------------------------- hull shape
def keel_z(x):
    xi = np.asarray(x) / L
    return (np.where(xi < 0.25, 0.35 * ((0.25 - xi) / 0.25) ** 2, 0.0)
            + np.where(xi > 0.7, 1.0 * ((xi - 0.7) / 0.3) ** 2, 0.0))


def deck_z(x):
    return 1.85 + 0.45 * (np.asarray(x) / L) ** 2


def gunwale_z(x):
    return deck_z(x) + BULWARK


def half_beam(x):
    xi = np.asarray(x) / L
    aft = 0.86 + 0.14 * np.sin(np.clip(xi / 0.4, 0, 1) * np.pi / 2)
    fwd = np.sqrt(np.clip(1 - ((xi - 0.4) / 0.6) ** 2, 0, 1))
    return np.maximum(BEAM / 2 * np.where(xi < 0.4, aft, fwd), 0.03)


def section_exp(x):
    """Exponent 2/p of the superellipse section: p=2.6 round bilge amidships, 1.2 V at the bow."""
    return 2 / np.interp(np.asarray(x) / L, [0, 0.3, 0.55, 0.8, 1.0], [2.2, 2.6, 2.6, 1.7, 1.2])


def hull_xyz(x, v):
    """Outer hull surface; v in [-1, 1]: -1 starboard gunwale, 0 keel, +1 port gunwale."""
    X, Vv = np.meshgrid(x, v, indexing='ij')
    phi = np.abs(Vv) * np.pi / 2
    e = section_exp(X)
    zk, zg, W = keel_z(X), gunwale_z(X), half_beam(X)
    y = np.sign(Vv) * W * np.sin(phi) ** e
    z = zk + (zg - zk) * (1 - np.cos(phi) ** e)
    return np.stack([X, y, z], -1)


def half_width_at(x, z):
    """Half-breadth of the outer hull at height z."""
    zk, zg, W, e = keel_z(x), gunwale_z(x), half_beam(x), section_exp(x)
    c = np.clip(1 - (z - zk) / (zg - zk), 0, 1)
    phi = np.arccos(c ** (1 / e))
    return W * np.sin(phi) ** e


def deck_half_width(x):
    return np.maximum(half_width_at(x, deck_z(x)) - PLATE - 0.005, 0.0)


SHIP_INSIDE = np.array([L / 2, 0, 1.2])


def clamp_y(P, Pin):
    Pin = Pin.copy()
    crossed = (np.sign(Pin[..., 1]) != np.sign(P[..., 1])) & (np.abs(P[..., 1]) > 1e-9)
    Pin[..., 1] = np.where(crossed, 0.0, Pin[..., 1])
    return Pin


def ragged(theta, seed, amp):
    g = R(seed)
    k = np.arange(1, 7)
    a, ph = g.normal(size=6) / k, g.uniform(0, 2 * np.pi, 6)
    return 1 + amp * np.sum(a[:, None] * np.cos(np.outer(k, np.ravel(theta)) + ph[:, None]), 0).reshape(np.shape(theta))


def build_hull():
    nu, nv = 120, 96
    x, v = np.linspace(0, L, nu + 1), np.linspace(-1, 1, nv + 1)
    P = hull_xyz(x, v)
    N0, _ = grid_normals(P, SHIP_INSIDE)
    # girth coordinate s (metres along the section, signed, 0 on the keel)
    ds = np.linalg.norm(np.diff(P, axis=1), axis=-1)
    S = np.concatenate([np.zeros((nu + 1, 1)), np.cumsum(ds, axis=1)], 1)
    S -= S[:, nv // 2][:, None]
    X, Z = P[..., 0], P[..., 2]
    topside = smoothstep(0.3, 0.6, Z - keel_z(X)) * (1 - smoothstep(-0.1, 0.0, Z - deck_z(X)))
    near_deck = np.exp(-((Z - deck_z(X)) / 0.15) ** 2)
    disp = 0.018 * noise2((nu + 1, nv + 1), beta=3.0, seed='hull_dents') * (1 - 0.8 * near_deck)
    disp -= 0.010 * np.sin(np.pi * X / 0.6) ** 2 * topside   # plating sagging between frames
    keep = np.ones((nu, nv), bool)
    cx, cs = 0.5 * (X[:-1, :-1] + X[1:, 1:]), 0.5 * (S[:-1, :-1] + S[1:, 1:])
    cz = 0.25 * (Z[:-1, :-1] + Z[1:, :-1] + Z[:-1, 1:] + Z[1:, 1:])

    # breach in the starboard bilge, forward of amidships, plates torn inwards
    xb, jb = 7.6, int(round((-0.58 + 1) / 2 * nv))
    sb = S[int(round(xb / L * nu)), jb]

    def rho(xx, ss):
        th = np.arctan2((ss - sb) / 0.62, (xx - xb) / 1.0)
        return np.hypot((xx - xb) / 1.0, (ss - sb) / 0.62) / ragged(th, 'breach', 0.35)
    rv, rc = rho(X, S), rho(cx, cs)
    thc = np.arctan2((cs - sb) / 0.62, (cx - xb) / 1.0)
    petal = (rc > 0.7) & (ragged(thc, 'petals', 1.2) > 1.25)
    keep &= ~((rc < 1.0) & ~petal)
    below_deck = 1 - smoothstep(-0.7, -0.25, Z - deck_z(X))
    disp -= 0.22 * np.exp(-((rv - 1.0) / 0.35) ** 2) * (rv > 0.75) * below_deck
    disp -= np.where(rv < 1.0, 0.15 + 0.6 * (1 - rv), 0.0)

    # broken bulwark: gaps with ragged stubs
    g = R('bulwark')
    for side, gaps in ((-1, [(3.0, 3.9), (8.4, 9.9)]), (1, [(5.0, 6.6), (9.8, 10.4)])):
        sidecell = (np.sign(0.5 * (v[:-1] + v[1:])) == side)[None, :]
        for x0, x1 in gaps:
            cut = deck_z(cx) + 0.03 + 0.3 * g.uniform(0, 1, (nu, 1)) * (np.abs(cx - 0.5 * (x0 + x1)) > 0.25 * (x1 - x0))
            keep &= ~(sidecell & (cx > x0) & (cx < x1) & (cz > cut))
    # rust-through holes in the topsides
    for k in range(14):
        i0, j0 = g.integers(5, nu - 12), g.integers(8, nv - 8)
        if not (WL < cz[i0, j0] < deck_z(cx[i0, j0]) - 0.15):
            continue
        keep[i0:i0 + g.integers(1, 3), j0:j0 + g.integers(1, 3)] = False

    P = P + disp[..., None] * N0
    UV = np.stack(np.broadcast_arrays(X / L, 1 - (v[None, :] + 1) / 2), -1)  # image row 0 = starboard gunwale
    # inside of the shell: the texture half a hull length away, so no name shows through
    hull = grid_shell(P, keep, PLATE, UV, SHIP_INSIDE, clamp=clamp_y, UV_inner=UV + [0.5, 0.0])
    return hull


def build_transom():
    ns, nw = 22, 40
    s, w = np.linspace(0, 1, ns + 1), np.linspace(-1, 1, nw + 1)
    phi = s * np.pi / 2
    e, zk, zg, W = section_exp(0.0), keel_z(0.0), gunwale_z(0.0), half_beam(0.0)
    ye = W * np.sin(phi) ** e
    z = zk + (zg - zk) * (1 - np.cos(phi) ** e)
    Y = w[None, :] * ye[:, None]
    Zg = np.repeat(z[:, None], nw + 1, 1)
    P = np.stack([np.zeros_like(Y), Y, Zg], -1)
    # paint atlas: transom region at (2.9, 4.5) m, port side on the left as seen from astern
    UV = np.stack([(2.9 + (1.85 - Y)) / ATLAS, 1 - (4.5 + (gunwale_z(0.0) - Zg)) / ATLAS], -1)
    return grid_shell(P, np.ones((ns, nw), bool), PLATE, UV, SHIP_INSIDE)


DECK_TEX = (12.8, 4.8)  # metres covered by the deck (wood) texture, v centred on y=0


def deck_surface(x, y):
    hw = deck_half_width(x)
    return deck_z(x) + CAMBER * (1 - np.clip(y / np.maximum(hw, 1e-6), -1, 1) ** 2)


def build_deck():
    xs = np.linspace(0.05, L, 400)
    x_end = xs[deck_half_width(xs) > 0.15][-1]
    nu, nv = 112, 48
    x, w = np.linspace(0.05, x_end, nu + 1), np.linspace(-1, 1, nv + 1)
    X, Wg = np.meshgrid(x, w, indexing='ij')
    Y = Wg * deck_half_width(X)
    Z = deck_z(X) + CAMBER * (1 - Wg ** 2)
    cx, cy = 0.25 * (X[:-1, :-1] + X[1:, :-1] + X[:-1, 1:] + X[1:, 1:]), 0.25 * (Y[:-1, :-1] + Y[1:, :-1] + Y[:-1, 1:] + Y[1:, 1:])
    keep = np.ones((nu, nv), bool)
    keep &= ~((cx > 6.3) & (cx < 7.7) & (np.abs(cy) < 0.65))     # fish hold hatch
    keep &= ~((cx > 0.9) & (cx < 1.5) & (np.abs(cy) < 0.45))     # engine room hatch
    # collapsed deck by the breach, sagging around the hole
    rr = np.hypot((X - 8.7) / 0.8, (Y + 0.75) / 0.65)
    th = np.arctan2(Y + 0.75, X - 8.7)
    rn = rr / ragged(th, 'deck_hole', 0.3)
    rc = np.hypot((cx - 8.7) / 0.8, (cy + 0.75) / 0.65) / ragged(np.arctan2(cy + 0.75, cx - 8.7), 'deck_hole', 0.3)
    keep &= ~(rc < 1.0)
    Z = Z - 0.28 * np.exp(-((rn - 1) / 0.45) ** 2) * (rn > 0.8) * (1 - smoothstep(0.7, 1.0, np.abs(Wg)))
    Z = Z + 0.012 * noise2((nu + 1, nv + 1), beta=3.0, seed='deck_warp')
    P = np.stack([X, Y, Z], -1)
    UV = np.stack([X / DECK_TEX[0], 1 - (Y + DECK_TEX[1] / 2) / DECK_TEX[1]], -1)
    return grid_shell(P, keep, 0.06, UV, np.array([L / 2, 0, -10.0]))


ATLAS = 7.2  # metres covered by the paint atlas (wheelhouse walls, roof, transom, door)


def atlas_uv(a0, b0, flip_a=False, size_a=0.0, top=0.0):
    """Atlas UV: region origin (a0, b0) in metres, image rows downwards from the top edge."""
    def f(A, B):
        aa = (size_a - A) if flip_a else A
        return (a0 + aa) / ATLAS, 1 - (b0 + (top - B)) / ATLAS
    return f


CABIN_WINDOWS = {
    'front': [(0.2, 0.8, 1.2, 1.7), (0.9, 1.4, 1.2, 1.7), (1.5, 2.1, 1.2, 1.7)],
    'rear': [(0.8, 1.5, 0.0, 1.8), (1.75, 2.1, 1.2, 1.6)],
    'port': [(0.2, 0.8, 0.0, 1.8), (1.3, 1.9, 1.2, 1.7)],
    'stbd': [(0.4, 1.0, 1.2, 1.7), (1.3, 1.9, 1.2, 1.7)],
}
# atlas region origin (metres) and wall length, per wall
CABIN_ATLAS = {'front': (0.1, 0.1, 2.3), 'rear': (2.5, 0.1, 2.3), 'port': (0.1, 2.3, 2.35), 'stbd': (2.6, 2.3, 2.35)}


def build_cabin():
    x0, x1 = CABIN_X
    zb = float(deck_z(x0))
    zt = zb + CABIN_H
    inside = np.array([0.5 * (x0 + x1), 0.0, zb + 1.0])
    t, cell = 0.05, 0.05
    walls = []
    # Front wall, seen from ahead (looking aft): starboard (-y) on the left, so a runs along +y.
    walls.append(plate((x1, -CABIN_Y, zb), (0, 1, 0), (0, 0, 1), 2.3, CABIN_H, cell, t, inside,
                       CABIN_WINDOWS['front'], atlas_uv(0.1, 0.1, top=CABIN_H))[0])
    # Rear wall seen from astern: port (+y) is on the left, so a runs along -y.
    walls.append(plate((x0, CABIN_Y, zb), (0, -1, 0), (0, 0, 1), 2.3, CABIN_H, cell, t, inside,
                       CABIN_WINDOWS['rear'], atlas_uv(2.5, 0.1, top=CABIN_H))[0])
    # Port wall seen from port: bow (+x) on the left, a runs along -x.
    walls.append(plate((x1 - 0.025, CABIN_Y - 0.005, zb), (-1, 0, 0), (0, 0, 1), 2.35, CABIN_H, cell, t, inside,
                       CABIN_WINDOWS['port'], atlas_uv(0.1, 2.3, top=CABIN_H))[0])
    # Starboard wall seen from starboard: bow on the right, a runs along +x.
    walls.append(plate((x0 + 0.025, -CABIN_Y + 0.005, zb), (1, 0, 0), (0, 0, 1), 2.35, CABIN_H, cell, t, inside,
                       CABIN_WINDOWS['stbd'], atlas_uv(2.6, 2.3, top=CABIN_H))[0])

    # roof with a caved-in, holed middle
    def roof_disp(A, B):
        r = np.hypot((A - 1.5) / 0.9, (B - 1.35) / 0.8)
        return -0.16 * np.exp(-r ** 2) + 0.01 * noise2(A.shape, beta=3.0, seed='roof')
    rx0, ry0 = x0 - 0.1, -CABIN_Y - 0.1
    roof_holes = [(1.25, 1.65, 1.05, 1.45), (1.45, 1.75, 1.2, 1.6)]
    walls.append(plate((rx0, ry0, zt), (1, 0, 0), (0, 1, 0), 2.6, 2.5, cell, t, inside, roof_holes,
                       lambda A, B: ((0.1 + A) / ATLAS, 1 - (4.5 + B) / ATLAS), disp=roof_disp)[0])
    # door torn off, lying on the deck by the port door
    door = box((0.6, 0.04, 1.8)).uv_map(ATLAS, (4.9, 5.1))   # free atlas corner, rows 0.3-2.1 m
    walls.append(door.transform(trans(3.3, 1.55, float(deck_surface(3.3, 1.55)) + 0.08) @ rot('x', 80) @ rot('y', 90)))
    return merge(walls)


def build_ship_metal():
    """Steel fittings in the ship frame (rust texture, 2 m tile)."""
    parts = []
    g = R('metal')
    x0, x1 = CABIN_X
    zb = float(deck_z(x0))
    zd = lambda x, y=0.0: float(deck_surface(x, y))  # noqa: E731
    # mast stump with a jagged break
    parts.append(cylinder(0.1, 1.0, trans(5.3, 0, zd(5.3) - 0.05), jag=g.uniform(-0.25, 0.05, 24)))
    # rubbing strakes along the deck line, both sides
    xs = np.linspace(0.08, 10.9, 90)
    for side in (-1, 1):
        y = side * (half_width_at(xs, deck_z(xs) - 0.03) + 0.015)
        parts.append(tube_along(np.stack([xs, y, deck_z(xs) - 0.03], 1), 0.045))
    # stern gantry (A-frame) with braces and a hanging block
    tops = []
    for side in (-1, 1):
        base = np.array([0.45, side * 1.40, zd(0.45, side * 1.4) - 0.05])
        top = np.array([-0.25, side * 1.20, zb + 3.0])
        parts.append(cylinder_between(base, top, 0.08))
        mid = base + 0.6 * (top - base)
        parts.append(cylinder_between(mid, [1.5, side * 1.35, zd(1.5, side * 1.35) - 0.05], 0.05))
        tops.append(top)
    parts.append(cylinder_between(tops[0] + [0, -0.1, 0], tops[1] + [0, 0.1, 0], 0.09))
    parts.append(box((0.18, 0.12, 0.32), trans(-0.25, 0.25, zb + 2.7) @ rot('x', 8)))
    # trawl winch: drum, flanges, base
    xw = 5.85
    zw = zd(xw) + 0.42
    parts.append(cylinder_between([xw, -0.5, zw], [xw, 0.5, zw], 0.22))
    for yy in (-0.52, 0.48):
        parts.append(cylinder_between([xw, yy, zw], [xw, yy + 0.04, zw], 0.36))
    parts.append(box((0.55, 1.3, 0.22), trans(xw, 0, zd(xw) + 0.06)))
    # bollards
    for bx in (0.9, 10.2):
        for side in (-1, 1):
            by = side * (float(deck_half_width(bx)) - 0.25)
            parts.append(cylinder(0.08, 0.32, trans(bx, by, zd(bx, by) - 0.04)))
            parts.append(cylinder(0.115, 0.04, trans(bx, by, zd(bx, by) + 0.28)))
    # hatch coamings: fish hold, engine room
    for (xa, xb_, hy, hh) in ((6.3, 7.7, 0.65, 0.38), (0.9, 1.5, 0.45, 0.22)):
        for yy in (-hy, hy):
            parts.append(box((xb_ - xa + 0.06, 0.06, hh), trans(0.5 * (xa + xb_), yy, zd(0.5 * (xa + xb_), yy) + hh / 2 - 0.08)))
        for xx in (xa, xb_):
            parts.append(box((0.06, 2 * hy, hh), trans(xx, 0, zd(xx) + hh / 2 - 0.08)))
    # exhaust stack on the wheelhouse roof, bent over
    parts.append(cylinder(0.08, 0.9, trans(x0 + 0.3, 0.75, zb + CABIN_H - 0.05) @ rot('x', -25)))
    # console and steering wheel inside the wheelhouse
    parts.append(box((0.35, 1.6, 0.95), trans(x1 - 0.25, 0, zb + 0.47)))
    Tw = trans(x1 - 0.5, 0.1, zb + 1.15) @ rot('y', -70)
    parts.append(torus(0.22, 0.022, Tw))
    parts.append(cylinder(0.04, 0.12, Tw @ trans(0, 0, -0.06)))
    for k in range(6):
        a = k * np.pi / 3
        parts.append(cylinder_between(apply(Tw, [0, 0, 0]), apply(Tw, [0.22 * np.cos(a), 0.22 * np.sin(a), 0]), 0.012, n=8))
    parts.append(cylinder_between([x1 - 0.42, 0.1, zb + 1.05], apply(Tw, [0, 0, 0]), 0.025, n=10))
    # stern gear: skeg shoe, rudder, shaft and a three-bladed propeller
    parts.append(box((1.75, 0.10, 0.07), trans(-0.1, 0, 0.035)))
    parts.append(box((0.62, 0.06, 1.0), trans(-0.66, 0, 0.57) @ rot('z', 12)))
    parts.append(cylinder_between([0.6, 0, 0.62], [-0.3, 0, 0.62], 0.05))
    hub = trans(-0.12, 0, 0.62) @ rot('y', -90)
    parts.append(cylinder(0.09, 0.2, hub))
    for k in range(3):
        a = 120 * k + 20
        Tb = hub @ trans(0, 0, 0.1) @ rot('z', a) @ trans(0.27, 0, 0) @ rot('x', 35)
        parts.append(box((0.36, 0.22, 0.025), Tb))
    # deadwood plate under the stern, from the keel line down to the baseline
    nx = 30
    xx = np.linspace(-0.05, 3.0, nx + 1)
    tt = np.linspace(0, 1, 6)
    Xg, Tg = np.meshgrid(xx, tt, indexing='ij')
    P = np.stack([Xg, np.full_like(Xg, 0.06), Tg * (keel_z(np.maximum(Xg, 0)) + 0.08)], -1)
    parts.append(grid_shell(P, np.ones((nx, 5), bool), 0.12, P[..., [0, 2]], np.array([1.5, -5.0, 0.2])))
    # old tyres hung over the starboard side as fenders
    tyres = []
    for tx in (2.6, 4.2, 5.8):   # clear of the breach (x 6.6-8.6) and the bow number
        hw = float(half_width_at(tx, deck_z(tx) - 0.5))
        tyres.append(torus(0.30, 0.11, trans(tx, -hw - 0.11, float(deck_z(tx)) - 0.5) @ rot('x', 90)))
    return merge(parts), merge(tyres)


# ---------------------------------------------------------------- seabed
def seabed_grid():
    n = int(round(2 * SEABED_HALF / SEABED_STEP))
    ax = np.linspace(-SEABED_HALF, SEABED_HALF, n + 1)
    X, Y = np.meshgrid(ax, ax, indexing='ij')
    h = 0.10 * noise2((n + 1, n + 1), beta=3.2, seed='seabed_low')
    h += 0.015 * noise2((n + 1, n + 1), beta=1.5, seed='seabed_mid')
    # sand ripples, crest lines warped, fading out in the scour zone by the wreck
    warp = noise2((n + 1, n + 1), beta=3.5, seed='ripple_warp')
    a = np.radians(28)
    rip = np.sin(2 * np.pi * (X * np.cos(a) + Y * np.sin(a)) / 1.3 + 1.8 * warp)
    # wreck footprint in plan (ship plan coordinates, ignoring list and trim)
    xs, ys = X + L / 2, Y
    e = np.hypot((xs - L / 2) / 6.4, (ys - 0.4) / 2.3)
    h += 0.035 * rip * smoothstep(1.15, 1.9, e)
    # sediment berm against the hull, heaped on the low (port) side
    side = 0.45 + 0.55 * smoothstep(-1.5, 1.5, ys)
    h += 0.42 * side * np.exp(-((e - 1.0) / 0.22) ** 2)
    # sediment filling the hull
    h = np.where(e < 1.0, np.maximum(h, 0.12 + 0.05 * noise2((n + 1, n + 1), beta=2.5, seed='fill') * (e < 1)), h)
    # scour pits at bow and stern
    h -= 0.36 * np.exp(-(((xs - L - 0.6) / 1.8) ** 2 + (ys / 1.5) ** 2))
    h -= 0.18 * np.exp(-(((xs + 1.2) / 1.4) ** 2 + (ys / 1.5) ** 2))
    h = np.maximum(h, -0.5)
    # mesh border slopes gently down to the infinite plane
    r = np.maximum(np.abs(X), np.abs(Y))
    h = h * (1 - smoothstep(24.0, 29.0, r)) - (PLANE_DROP + 0.05) * smoothstep(25.0, SEABED_HALF, r)
    return ax, X, Y, h


def build_seabed(ax, X, Y, h):
    n = len(ax) - 1
    P = np.stack([X, Y, h], -1)
    N, flip = grid_normals(P, np.array([0, 0, -100.0]))
    gi = np.arange((n + 1) ** 2).reshape(n + 1, n + 1)
    q = np.stack([gi[:-1, :-1], gi[1:, :-1], gi[1:, 1:], gi[:-1, 1:]], -1).reshape(-1, 4)
    if flip:
        q = q[:, ::-1]
    UV = np.stack([X, Y], -1) / 4.0  # sand texture: 4 m tile
    return quads_to_mesh(P.reshape(-1, 3), N.reshape(-1, 3), UV.reshape(-1, 2), q)


# ---------------------------------------------------------------- textures
def tex_hull():
    H, W = 2048, 4096
    # ship-frame height of every texel, from a coarse grid of the hull surface
    cu, cv = np.linspace(0, L, 257), np.linspace(-1, 1, 129)
    Pc = hull_xyz(cu, cv)
    zmap = zoom(Pc[..., 2].T, (H / 129, W / 257), order=1)
    xcol = (np.arange(W) + 0.5) / W * L
    dz, gz = deck_z(xcol)[None, :], gunwale_z(xcol)[None, :]
    img = np.empty((H, W, 3), np.float32)
    img[:] = (0.13, 0.25, 0.32)                                     # topsides
    img[zmap < WL] = (0.42, 0.15, 0.10)                             # antifouling
    img[(zmap > WL - 0.03) & (zmap < WL + 0.10)] = (0.06, 0.06, 0.06)  # boot top
    img[zmap > gz - 0.10] = (0.78, 0.76, 0.69)                      # gunwale cap
    img[np.abs(zmap - dz) < 0.035] = (0.75, 0.73, 0.66)             # sheer stripe at the deck line
    # registration number on both bows (port side drawn rotated, see the UV layout)
    mask = text_mask('SD-27', 16)
    c0 = int(9.0 / L * W)
    for side in (-1, 1):
        col = zmap[:H // 2, c0 + 150] if side < 0 else zmap[H // 2:, c0 + 150]
        rows = np.nonzero(np.abs(col - (deck_z(9.6) - 0.42)) < 0.01)[0]
        r0 = int(rows.mean()) + (0 if side < 0 else H // 2)
        paste(img, mask, (0.85, 0.83, 0.76), r0 - mask.shape[0] // 2, c0, rot180=side > 0)
    # plate seams: strakes 0.75 m apart, butts staggered every 2.4 m
    strake = np.floor(zmap / 0.75)
    seam = np.abs(zmap / 0.75 - np.round(zmap / 0.75)) * 0.75 < 0.006
    butt = (np.abs(((xcol[None, :] + 0.8 * strake) % 2.4) - 1.2) > 1.2 - 0.006)
    img = mix(img, (0.05, 0.04, 0.03), 0.55 * (seam | butt))
    # weathering
    big = noise2((H, W), beta=2.4, seed='hull_rust')
    fine = noise2((H, W), beta=1.0, seed='hull_rust_f')
    rust = smoothstep(0.3, 0.95, big + 0.35 * fine)
    img = mix(img, np.array((0.36, 0.19, 0.09)) * 1.0, 0.85 * rust)
    streak = noise2((H, W), beta=1.6, seed='hull_streak', aniso=(1.0, 12.0))
    fade = np.exp(-np.clip(gz - zmap, 0, None) / 0.9)
    img = mix(img, (0.40, 0.21, 0.09), 0.55 * smoothstep(0.6, 1.8, streak) * fade)
    chip = noise2((H, W), beta=0.8, seed='hull_chip')
    img = mix(img, (0.30, 0.24, 0.19), 0.9 * smoothstep(1.9, 2.3, chip))
    growth = noise2((H, W), beta=1.9, seed='hull_growth')
    below = 0.45 + 0.55 * (zmap < WL + 0.3)
    img = mix(img, (0.20, 0.24, 0.12), 0.65 * smoothstep(0.0, 1.0, growth) * below)
    img = mix(img, (0.55, 0.50, 0.40), 0.45 * np.exp(-np.clip(zmap, 0, None) / 0.6))   # silt near the keel
    colony = smoothstep(0.4, 1.4, noise2((H, W), beta=2.2, seed='hull_barn_colony'))
    barn = dots((H, W), 18000, (1.5, 4.5), 'hull_barnacles', wrap=False,
                weight=colony * (0.3 + 0.7 * (zmap < WL + 0.4)))
    img = mix(img, (0.80, 0.77, 0.69), 0.9 * barn)
    img = mix(img, (0.15, 0.13, 0.10), 0.7 * dots((H, W), 25000, (0.8, 2.0), 'hull_pits', wrap=False))
    save_jpg(grain(img, 'hull'), 'hull.jpg')


def tex_atlas():
    S = 2048
    px = S / ATLAS
    img = np.empty((S, S, 3), np.float32)
    img[:] = (0.76, 0.75, 0.69)                                     # wheelhouse paint
    rr = (np.arange(S) + 0.5) / px                                  # metres from the top edge
    cc = (np.arange(S) + 0.5) / px
    RR, CC = np.meshgrid(rr, cc, indexing='ij')
    # transom region: hull colours by height, name across the top
    tr = (CC > 2.9) & (CC < 6.6) & (RR > 4.5) & (RR < 6.6)
    zt = gunwale_z(0.0) - (RR - 4.5)
    img[tr] = (0.10, 0.23, 0.33)
    img[tr & (zt < WL)] = (0.42, 0.15, 0.10)
    img[tr & (zt > WL - 0.03) & (zt < WL + 0.10)] = (0.06, 0.06, 0.06)
    img[tr & (zt > gunwale_z(0.0) - 0.10)] = (0.78, 0.76, 0.69)
    name = text_mask('KAIYO MARU', 9)
    paste(img, name, (0.85, 0.83, 0.76), int(4.95 * px), int((4.75 - name.shape[1] / px / 2) * px))
    # dark window and door frames on the walls, rust bleeding below them
    bleed = np.zeros((S, S), np.float32)
    for wall, holes in CABIN_WINDOWS.items():
        a0, b0, _ = CABIN_ATLAS[wall]
        for ha0, ha1, hb0, hb1 in holes:
            c0, c1 = a0 + ha0, a0 + ha1
            r0, r1 = b0 + (CABIN_H - hb1), b0 + (CABIN_H - hb0)
            fr = (CC > c0 - 0.05) & (CC < c1 + 0.05) & (RR > r0 - 0.05) & (RR < r1 + 0.05)
            img[fr] = (0.20, 0.20, 0.19)
            bleed += ((CC > c0) & (CC < c1) & (RR > r1) & (RR < r1 + 0.9)) * np.exp(-(RR - r1) / 0.35)
    streak = noise2((S, S), beta=1.5, seed='atlas_streak', aniso=(1.0, 10.0))
    img = mix(img, (0.42, 0.22, 0.09), 0.6 * bleed * smoothstep(0.0, 1.2, streak))
    img = mix(img, (0.42, 0.22, 0.09), 0.5 * smoothstep(1.0, 2.2, streak) * (RR < 4.45))
    # panel seams on the walls
    seam = ((np.abs(CC % 0.6 - 0.3) > 0.297) | (np.abs(RR % 0.7 - 0.35) > 0.347)) & (RR < 4.45)
    img = mix(img, (0.25, 0.24, 0.22), 0.6 * seam)
    big = noise2((S, S), beta=2.3, seed='atlas_rust')
    img = mix(img, (0.34, 0.18, 0.09), 0.85 * smoothstep(0.7, 1.2, big + 0.3 * noise2((S, S), 1.0, 'atlas_f')))
    peel = noise2((S, S), beta=1.2, seed='atlas_peel')
    img = mix(img, (0.45, 0.42, 0.36), 0.8 * smoothstep(1.4, 1.6, peel))
    img = mix(img, (0.22, 0.26, 0.13), 0.55 * smoothstep(0.2, 1.4, noise2((S, S), 1.9, 'atlas_growth')))
    img = mix(img, (0.80, 0.77, 0.69), 0.85 * dots((S, S), 9000, (1.0, 3.5), 'atlas_barn', wrap=False))
    save_jpg(grain(img, 'atlas'), 'paint.jpg')


def tex_wood():
    H, W = 2048, 4096
    g = R('wood')
    y = (np.arange(H) + 0.5) / H * DECK_TEX[1]                      # metres from the top edge (starboard)
    x = (np.arange(W) + 0.5) / W * DECK_TEX[0]
    Y, X = np.meshgrid(y, x, indexing='ij')
    pw = 0.12
    plank = np.floor(Y / pw).astype(int)
    npl = plank.max() + 1
    tone = g.uniform(0.75, 1.15, npl)[plank]
    off = g.uniform(0, 3.0, npl)[plank]
    img = np.empty((H, W, 3), np.float32)
    img[:] = (0.36, 0.30, 0.23)
    img *= tone[..., None]
    gr = noise2((H, W), beta=1.8, seed='wood_grain', aniso=(25.0, 1.0))
    img *= (1 + 0.12 * np.sin(6 * gr + 0.5 * plank))[..., None]
    gap = np.abs(Y / pw - np.round(Y / pw)) * pw < 0.005
    butt = np.abs(((X + off) % 3.0) - 1.5) > 1.5 - 0.004
    img = mix(img, (0.06, 0.05, 0.04), 0.85 * (gap | butt))
    nail = (np.abs(((X + 0.25) % 0.5) - 0.25) > 0.25 - 0.006) & (np.abs(((Y % pw) - pw / 2)) > 0.025) & (np.abs(((Y % pw) - pw / 2)) < 0.035)
    img = mix(img, (0.12, 0.08, 0.06), 0.8 * nail)
    img = mix(img, (0.42, 0.42, 0.38), 0.45 * smoothstep(-0.5, 1.5, noise2((H, W), 2.2, 'wood_silver')))
    img = mix(img, (0.16, 0.20, 0.10), 0.6 * smoothstep(0.4, 1.4, noise2((H, W), 2.0, 'wood_algae')))
    img = mix(img, (0.58, 0.52, 0.40), 0.6 * smoothstep(0.8, 1.6, noise2((H, W), 2.4, 'wood_silt')))
    img = mix(img, (0.08, 0.07, 0.05), 0.7 * smoothstep(1.6, 2.2, noise2((H, W), 1.3, 'wood_rot')))
    save_jpg(grain(img, 'wood', 0.08), 'wood.jpg')


def tex_rust():
    S = 2048
    a = noise2((S, S), 2.3, 'rust_a')
    b = noise2((S, S), 1.3, 'rust_b')
    img = np.empty((S, S, 3), np.float32)
    img[:] = (0.24, 0.13, 0.07)
    img = mix(img, (0.52, 0.27, 0.10), smoothstep(-0.3, 1.2, a + 0.4 * b))
    img = mix(img, (0.10, 0.07, 0.05), smoothstep(0.6, 1.6, -a + 0.5 * b))
    img = mix(img, (0.30, 0.32, 0.27), 0.8 * smoothstep(1.5, 1.7, noise2((S, S), 1.6, 'rust_paint')))
    img = mix(img, (0.18, 0.22, 0.11), 0.5 * smoothstep(0.5, 1.5, noise2((S, S), 2.0, 'rust_algae')))
    img = mix(img, (0.08, 0.05, 0.03), 0.8 * dots((S, S), 30000, (0.8, 2.5), 'rust_pits'))
    img = mix(img, (0.78, 0.75, 0.67), 0.85 * dots((S, S), 3000, (1.5, 5.0), 'rust_barn'))
    save_jpg(grain(img, 'rust', 0.10), 'rust.jpg')


def tex_rock():
    S = 2048
    a = noise2((S, S), 2.4, 'rock_a')
    img = np.empty((S, S, 3), np.float32)
    img[:] = (0.42, 0.40, 0.36)
    img *= (1 + 0.18 * a)[..., None]
    ridge = 1 - np.abs(noise2((S, S), 2.0, 'rock_crack'))
    img = mix(img, (0.14, 0.13, 0.12), 0.7 * smoothstep(0.93, 0.995, ridge))
    img = mix(img, (0.70, 0.52, 0.58), 0.7 * smoothstep(0.9, 1.5, noise2((S, S), 1.8, 'rock_coralline')))
    img = mix(img, (0.20, 0.25, 0.12), 0.55 * smoothstep(0.3, 1.3, noise2((S, S), 1.9, 'rock_algae')))
    img = mix(img, (0.60, 0.54, 0.42), 0.5 * smoothstep(0.6, 1.6, noise2((S, S), 2.6, 'rock_silt')))
    img = mix(img, (0.85, 0.83, 0.78), 0.8 * dots((S, S), 4000, (1.0, 3.5), 'rock_barn'))
    save_jpg(grain(img, 'rock', 0.12), 'rock.jpg')


def tex_sand():
    S = 2048
    img = np.empty((S, S, 3), np.float32)
    img[:] = (0.66, 0.59, 0.45)
    img *= (1 + 0.10 * noise2((S, S), 2.6, 'sand_tone'))[..., None]
    img = mix(img, (0.52, 0.47, 0.38), 0.5 * smoothstep(0.3, 1.4, noise2((S, S), 2.2, 'sand_dark')))
    img *= (1 + 0.10 * noise2((S, S), 0.2, 'sand_grains'))[..., None]
    img = mix(img, (0.36, 0.33, 0.28), 0.85 * dots((S, S), 9000, (1.2, 4.0), 'sand_pebbles'))
    img = mix(img, (0.88, 0.85, 0.78), 0.85 * dots((S, S), 6000, (1.5, 6.0), 'sand_shells', aspect=(0.3, 0.7)))
    img = mix(img, (0.20, 0.18, 0.14), 0.7 * dots((S, S), 12000, (0.6, 1.6), 'sand_detritus'))
    # Wet seabed sand: scale to a mean linear albedo of ~0.18 (dry-sand tones above give ~0.29)
    img *= 0.80
    save_jpg(grain(img, 'sand', 0.10), 'sand.jpg')


# ---------------------------------------------------------------- output
def to_ned(m):
    return m.transform(W_TO_NED)


def write_obj(m, name):
    used = np.unique(m.F)
    remap = np.full(len(m.V), -1, np.int64)
    remap[used] = np.arange(len(used))
    V, N, UV, F = m.V[used], m.N[used], m.UV[used], remap[m.F] + 1
    path = os.path.join(OUT, 'meshes', name)
    with open(path, 'w') as f:
        f.write(f'# {name}: generated by tools/wreck_gen.py, world NED frame (metres)\n')
        f.write(''.join('v %.5f %.5f %.5f\n' % tuple(v) for v in V))
        f.write(''.join('vt %.5f %.5f\n' % tuple(t) for t in UV))
        f.write(''.join('vn %.4f %.4f %.4f\n' % tuple(n) for n in N))
        f.write(''.join('f %d/%d/%d %d/%d/%d %d/%d/%d\n' % (a, a, a, b, b, b, c, c, c) for a, b, c in F))
    print(f'  {name}: {len(V)} vertices, {len(F)} triangles')
    return m


def write_ply(meshes, name):
    m = merge(meshes)
    path = os.path.join(OUT, 'ground_truth', name)
    with open(path, 'wb') as f:
        f.write((f'ply\nformat binary_little_endian 1.0\ncomment world NED frame, metres\n'
                 f'element vertex {len(m.V)}\nproperty float x\nproperty float y\nproperty float z\n'
                 f'element face {len(m.F)}\nproperty list uchar int vertex_indices\nend_header\n').encode())
        f.write(m.V.astype('<f4').tobytes())
        fa = np.zeros(len(m.F), dtype=[('n', 'u1'), ('i', '<i4', 3)])
        fa['n'], fa['i'] = 3, m.F
        f.write(fa.tobytes())


def main():
    for d in ('meshes', 'textures', 'ground_truth'):
        os.makedirs(os.path.join(OUT, d), exist_ok=True)

    print('wreck: textures')
    tex_hull()
    tex_atlas()
    tex_wood()
    tex_rust()
    tex_rock()
    tex_sand()

    print('wreck: meshes')
    ax, X, Y, h = seabed_grid()
    hgt = RegularGridInterpolator((ax, ax), h)
    hz = lambda x, y: float(hgt([[x, y]])[0])  # noqa: E731

    ship = lambda m: m.transform(T_SHIP)  # noqa: E731
    hull = build_hull()
    paint = merge([build_cabin(), build_transom()])
    deck = build_deck()
    metal_ship, tyres_ship = build_ship_metal()

    # site debris, site frame W (port side = +y)
    g = R('debris')
    metal, wood, rocks, floats = [], [], [], []

    def on_seabed(x, y, z_off=0.0):
        return trans(x, y, hz(x, y) + z_off)

    # fallen mast lying off the port side, with its crosstree sticking up
    mp0, mp1 = np.array([-0.5, 3.0]), np.array([1.3, 8.4])
    p0 = np.array([*mp0, hz(*mp0) + 0.06])
    p1 = np.array([*mp1, hz(*mp1) + 0.04])
    metal.append(cylinder_between(p0, p1, 0.09, jag=g.uniform(-0.15, 0.0, 24)))
    pc = p0 + 0.72 * (p1 - p0)
    dirm = (p1 - p0) / np.linalg.norm(p1 - p0)
    perp = np.cross(dirm, [0, 0, 1.0])
    perp /= np.linalg.norm(perp)
    metal.append(cylinder_between(pc - 0.55 * perp * 0.6 + [0, 0, -0.35], pc + 0.6 * perp * 0.6 + [0, 0, 0.55], 0.045))
    # boom from the deck over the broken port bulwark onto the seabed
    b0 = apply(T_SHIP, [4.9, 0.6, float(deck_surface(4.9, 0.6)) + 0.3])
    b1 = np.array([1.8, 4.6, hz(1.8, 4.6) + 0.05])
    metal.append(cylinder_between(b0, b1, 0.06))
    # oil drums: one upright half buried, two on their side; hoops around them
    for x, y, upright, yaw in ((3.0, -3.4, False, 35), (-2.2, 4.4, True, 0), (8.4, -2.6, False, -70)):
        if upright:
            T = on_seabed(x, y, -0.3)
        else:
            T = on_seabed(x, y, 0.24) @ rot('z', yaw) @ rot('y', 90) @ trans(0, 0, -0.44)
        metal.append(cylinder(0.29, 0.88, T, n=32))
        for zz in (0.29, 0.59):
            metal.append(torus(0.295, 0.015, T @ trans(0, 0, zz), n1=32, n2=6))
    # planks and fish crates (wood texture, random patches of it)
    for k in range(8):
        while True:
            x, y = g.uniform(-6, 12), g.uniform(-7, 8)
            e = math.hypot(x / 7.0, (y - 0.4) / 2.9)
            if e > 1.15 and np.hypot(*(np.array([x, y]) - SPAWN_W)) > 1.5:
                break
        ln = g.uniform(1.4, 2.6)
        T = on_seabed(x, y, 0.0) @ rot('z', g.uniform(0, 180)) @ rot('x', g.uniform(-6, 6))
        wood.append(box((ln, g.uniform(0.15, 0.24), 0.04), T).uv_map(DECK_TEX, (g.uniform(0, 9), g.uniform(0, 4))))
    for x, y, yaw in ((-0.6, -5.9, 20), (-4.2, 1.0, -35)):
        T = on_seabed(x, y, 0.1) @ rot('z', yaw) @ rot('x', 4)
        wood.append(box((0.8, 0.5, 0.32), T).uv_map(DECK_TEX, (g.uniform(0, 9), g.uniform(0, 4))))
    # rocks
    for k in range(14):
        while True:
            ang, dist = g.uniform(0, 2 * np.pi), g.uniform(4.5, 13)
            x, y = 2.0 * math.cos(ang) * dist / 1.4, math.sin(ang) * dist
            if np.hypot(*(np.array([x, y]) - SPAWN_W)) > 1.8:
                break
        r = g.uniform(0.15, 0.65)
        rocks.append(rock(r, f'rock{k}', on_seabed(x, y, 0.05 * r) @ rot('z', g.uniform(0, 360))))
    # tyres on the seabed (the fenders on the hull side are in parts_tyres already)
    tyres = [ship(tyres_ship)]
    for x, y, tilt in ((-2.5, -3.2, 8), (6.5, 4.4, 25)):
        tyres.append(torus(0.32, 0.11, on_seabed(x, y, 0.08) @ rot('x', tilt)))
    # net floats
    for k in range(7):
        x, y = g.uniform(-3, 11), g.uniform(-6, 7)
        if math.hypot(x / 7.0, (y - 0.4) / 2.9) < 1.1:
            continue
        floats.append(sphere(0.1, on_seabed(x, y, 0.04)))

    seabed = build_seabed(ax, X, Y, h)
    groups = {
        'seabed.obj': seabed,
        'hull.obj': ship(hull),
        'paint.obj': ship(paint),
        'deck.obj': merge([ship(deck)] + wood),
        'metal.obj': merge([ship(metal_ship)] + metal).uv_map(2.0),
        'rocks.obj': merge(rocks).uv_map(2.0),
        'tyres.obj': merge(tyres).uv_map(1.0),
        'floats.obj': merge(floats),
    }
    ned = {k: write_obj(to_ned(m), k) for k, m in groups.items()}

    write_ply([m for k, m in ned.items() if k != 'seabed.obj'], 'wreck.ply')
    write_ply([ned['seabed.obj']], 'seabed.ply')
    T_ned = W_TO_NED @ T_SHIP
    site = {
        'frame': 'world_ned (x north, y east, z down), metres',
        'seabed_depth': SEABED_DEPTH,
        'ship': {'length': L, 'beam': BEAM, 'roll_deg': ROLL, 'pitch_deg': PITCH, 'yaw_deg': YAW,
                 'T_world_ship': T_ned.round(6).tolist(),
                 'ship_frame': 'x forward from the transom, y to port, z up from the baseline'},
        'robot_spawn_xy': apply(W_TO_NED, [*SPAWN_W, 0.0])[:2].round(3).tolist(),
        'meshes': {k: {'vertices': int(len(np.unique(m.F))), 'triangles': int(len(m.F))} for k, m in ned.items()},
    }
    with open(os.path.join(OUT, 'ground_truth', 'site.json'), 'w') as f:
        json.dump(site, f, indent=2)
    print('wreck: done')


if __name__ == '__main__':
    main()
