"""Point-splat renderer for assembly meshes (npz from asm_export.py).
Supports orthographic views and an equidistant fisheye camera.
Usage as module: see functions.
"""
import json
import numpy as np
from PIL import Image


def load_npz(path):
    d = np.load(path, allow_pickle=False)
    names = json.loads(str(d["names"]))
    comps = []
    for i, nm in enumerate(names):
        comps.append({"name": nm[0], "inst": nm[1], "V": d[f"v{i}"], "F": d[f"f{i}"]})
    return comps


def sample(V, F, step=0.25, rng=None):
    """Return sampled points and normals on triangles (deterministic barycentric grid)."""
    if len(F) == 0:
        return np.zeros((0, 3)), np.zeros((0, 3))
    a = V[F[:, 0]]
    b = V[F[:, 1]]
    c = V[F[:, 2]]
    n = np.cross(b - a, c - a)
    area = 0.5 * np.linalg.norm(n, axis=1)
    nn = n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rng = rng or np.random.default_rng(0)
    cnt = np.maximum(1, np.ceil(area / (step * step)).astype(int))
    idx = np.repeat(np.arange(len(F)), cnt)
    u = rng.random(len(idx))
    v = rng.random(len(idx))
    m = u + v > 1
    u[m] = 1 - u[m]
    v[m] = 1 - v[m]
    P = a[idx] + (b[idx] - a[idx]) * u[:, None] + (c[idx] - a[idx]) * v[:, None]
    # add vertices too so that edges are covered
    return np.vstack([P, a, b, c]), np.vstack([nn[idx], nn, nn, nn])


PALETTE = np.array([
    [200, 60, 60], [60, 140, 200], [90, 180, 90], [220, 160, 40], [150, 90, 200],
    [60, 190, 190], [230, 120, 170], [140, 140, 140], [170, 120, 70], [100, 100, 220],
], dtype=np.float64)


def zbuffer(px, py, depth, col, W, H, bg=(255, 255, 255)):
    ok = (px >= 0) & (px < W) & (py >= 0) & (py < H) & np.isfinite(depth)
    px, py, depth, col = px[ok], py[ok], depth[ok], col[ok]
    lin = py * W + px
    order = np.lexsort((depth, lin))
    lin_s = lin[order]
    first = np.ones(len(lin_s), dtype=bool)
    first[1:] = lin_s[1:] != lin_s[:-1]
    img = np.empty((H * W, 3), dtype=np.uint8)
    img[:] = bg
    img[lin_s[first]] = col[order][first]
    idbuf = np.full(H * W, -1, dtype=np.int32)
    return img.reshape(H, W, 3), lin_s[first], order[first], ok


def shade(N, view_dir, base):
    l = -np.asarray(view_dir, dtype=float)
    l = l / np.linalg.norm(l)
    l2 = l + np.array([0.3, 0.5, 0.2])
    l2 /= np.linalg.norm(l2)
    k = 0.35 + 0.65 * np.abs(N @ l2)
    return np.clip(base * k[:, None], 0, 255).astype(np.uint8)


def gather(comps, step=0.25, colors=None, skip=None):
    P = []
    N = []
    C = []
    I = []
    for i, c in enumerate(comps):
        if skip and skip(c):
            continue
        p, n = sample(c["V"], c["F"], step)
        P.append(p)
        N.append(n)
        base = PALETTE[i % len(PALETTE)] if colors is None else np.asarray(colors(c, i), dtype=float)
        C.append(np.tile(base, (len(p), 1)))
        I.append(np.full(len(p), i))
    return np.vstack(P), np.vstack(N), np.vstack(C), np.concatenate(I)


def ortho(comps, right, up, scale=6.0, margin=10, step=0.2, colors=None, skip=None, out=None, bounds=None):
    """Orthographic view. right/up are world vectors for image +x/+y(up). Viewer looks along -(right x up)."""
    right = np.asarray(right, float)
    up = np.asarray(up, float)
    fwd = np.cross(right, up)  # points toward the viewer
    P, N, C, I = gather(comps, step, colors, skip)
    x = P @ right
    y = P @ up
    d = -(P @ fwd)  # smaller = closer to viewer
    if bounds is None:
        bounds = (x.min(), x.max(), y.min(), y.max())
    x0, x1, y0, y1 = bounds
    W = int((x1 - x0) * scale) + 2 * margin
    H = int((y1 - y0) * scale) + 2 * margin
    px = ((x - x0) * scale + margin).astype(int)
    py = (H - 1 - ((y - y0) * scale + margin)).astype(int)
    col = shade(N, -fwd, C)
    img, _, _, _ = zbuffer(px, py, d, col, W, H)
    im = Image.fromarray(img)
    if out:
        im.save(out)
    return im, bounds


def fisheye(comps, cam, fwd, up, size=900, fov_deg=180.0, step=0.15, colors=None, skip=None, out=None, return_ids=False):
    """Equidistant fisheye: r = f*theta. fov_deg full angle mapped to image inscribed circle."""
    fwd = np.asarray(fwd, float)
    fwd /= np.linalg.norm(fwd)
    up = np.asarray(up, float)
    up = up - (up @ fwd) * fwd
    up /= np.linalg.norm(up)
    right = np.cross(fwd, up)  # image +x ; chosen so that view is as seen from the camera
    P, N, C, I = gather(comps, step, colors, skip)
    v = P - np.asarray(cam, float)
    dist = np.linalg.norm(v, axis=1)
    zc = v @ fwd
    xc = v @ right
    yc = v @ up
    theta = np.arccos(np.clip(zc / np.maximum(dist, 1e-9), -1, 1))
    phi = np.arctan2(yc, xc)
    half = np.radians(fov_deg / 2)
    r = theta / half * (size / 2)
    px = (size / 2 + r * np.cos(phi)).astype(int)
    py = (size / 2 - r * np.sin(phi)).astype(int)
    depth = np.where(theta <= half, dist, np.inf)
    vd = v / np.maximum(dist[:, None], 1e-9)
    k = 0.3 + 0.7 * np.abs(np.einsum("ij,ij->i", N, vd))
    col = np.clip(C * k[:, None], 0, 255).astype(np.uint8)
    img, lin, sel, ok = zbuffer(px, py, depth, col, size, size, bg=(255, 255, 255))
    im = Image.fromarray(img)
    if out:
        im.save(out)
    if return_ids:
        ids = np.full(size * size, -1, dtype=np.int32)
        ids[lin] = I[ok][sel]
        return im, ids.reshape(size, size)
    return im
