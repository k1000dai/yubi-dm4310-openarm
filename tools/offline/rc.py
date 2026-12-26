"""Exact ray-cast renderers (embree) for component lists [{name, inst, V, F}]."""
import numpy as np
import trimesh
from trimesh.ray import ray_pyembree
from PIL import Image

PALETTE = np.array([
    [200, 60, 60], [60, 140, 200], [90, 180, 90], [220, 160, 40], [150, 90, 200],
    [60, 190, 190], [230, 120, 170], [140, 140, 140], [170, 120, 70], [100, 100, 220],
], dtype=np.float64)


class Scene:
    def __init__(self, comps, skip=None):
        Vs = []
        Fs = []
        ids = []
        off = 0
        self.comps = comps
        for i, c in enumerate(comps):
            if skip and skip(c):
                continue
            if len(c["F"]) == 0:
                continue
            Vs.append(c["V"])
            Fs.append(c["F"] + off)
            ids.append(np.full(len(c["F"]), i, dtype=np.int32))
            off += len(c["V"])
        self.V = np.vstack(Vs)
        self.F = np.vstack(Fs)
        self.face_comp = np.concatenate(ids)
        self.mesh = trimesh.Trimesh(self.V, self.F, process=False)
        self.rt = ray_pyembree.RayMeshIntersector(self.mesh)
        a = self.V[self.F[:, 0]]
        b = self.V[self.F[:, 1]]
        c_ = self.V[self.F[:, 2]]
        n = np.cross(b - a, c_ - a)
        self.fn = n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)

    def cast(self, origins, dirs):
        tri = self.rt.intersects_first(origins, dirs)
        return tri


def fisheye_rays(fwd, up, size, fov_deg):
    fwd = np.asarray(fwd, float)
    fwd /= np.linalg.norm(fwd)
    up = np.asarray(up, float)
    up = up - (up @ fwd) * fwd
    up /= np.linalg.norm(up)
    right = np.cross(fwd, up)
    # image x to the right as seen from the camera: use right-handed camera (x right, y up, z forward) => right = up x fwd
    right = np.cross(up, fwd)
    half = np.radians(fov_deg / 2)
    j, i = np.meshgrid(np.arange(size), np.arange(size))
    x = (j + 0.5 - size / 2) / (size / 2)
    y = -(i + 0.5 - size / 2) / (size / 2)
    r = np.sqrt(x * x + y * y)
    valid = r <= 1.0
    theta = r * half
    phi = np.arctan2(y, x)
    d = (np.sin(theta) * np.cos(phi))[..., None] * right + (np.sin(theta) * np.sin(phi))[..., None] * up + np.cos(theta)[..., None] * fwd
    return d, valid


def fisheye(scene, cam, fwd, up, size=700, fov_deg=180.0, colors=None, out=None):
    d, valid = fisheye_rays(fwd, up, size, fov_deg)
    D = d[valid]
    O = np.tile(np.asarray(cam, float), (len(D), 1))
    tri = scene.cast(O, D)
    ids = np.full((size, size), -1, dtype=np.int32)
    img = np.full((size, size, 3), 255, dtype=np.uint8)
    img[~valid] = (40, 40, 40)
    hit = tri >= 0
    comp = np.full(len(D), -1, dtype=np.int32)
    comp[hit] = scene.face_comp[tri[hit]]
    ids[valid] = comp
    n = scene.fn[tri[hit]]
    k = 0.3 + 0.7 * np.abs(np.einsum("ij,ij->i", n, D[hit]))
    if colors is None:
        base = PALETTE[comp[hit] % len(PALETTE)]
    else:
        lut = np.array([colors(c, i) for i, c in enumerate(scene.comps)], dtype=np.float64)
        base = lut[comp[hit]]
    col = np.clip(base * k[:, None], 0, 255).astype(np.uint8)
    flat = img[valid]
    flat[hit] = col
    img[valid] = flat
    im = Image.fromarray(img)
    if out:
        im.save(out)
    return im, ids


def ortho(scene, right, up, bounds, scale=4.0, colors=None, out=None, far=5000.0):
    right = np.asarray(right, float)
    up = np.asarray(up, float)
    toward = np.cross(right, up)  # toward the viewer
    x0, x1, y0, y1 = bounds
    W = int((x1 - x0) * scale)
    H = int((y1 - y0) * scale)
    j, i = np.meshgrid(np.arange(W), np.arange(H))
    xs = x0 + (j + 0.5) / scale
    ys = y1 - (i + 0.5) / scale
    O = xs[..., None] * right + ys[..., None] * up + far * toward
    O = O.reshape(-1, 3)
    D = np.tile(-toward, (len(O), 1))
    tri = scene.cast(O, D)
    hit = tri >= 0
    img = np.full((H * W, 3), 255, dtype=np.uint8)
    comp = scene.face_comp[tri[hit]]
    n = scene.fn[tri[hit]]
    l2 = toward + 0.35 * up + 0.25 * right
    l2 /= np.linalg.norm(l2)
    k = 0.35 + 0.65 * np.abs(n @ l2)
    if colors is None:
        base = PALETTE[comp % len(PALETTE)]
    else:
        lut = np.array([colors(c, i) for i, c in enumerate(scene.comps)], dtype=np.float64)
        base = lut[comp]
    img[hit] = np.clip(base * k[:, None], 0, 255).astype(np.uint8)
    im = Image.fromarray(img.reshape(H, W, 3))
    ids = np.full(H * W, -1, dtype=np.int32)
    ids[hit] = comp
    if out:
        im.save(out)
    return im, ids.reshape(H, W)
