"""Fastening walkthrough video for the YUBI x DM-J4310 x OpenArm 2.0 gripper.

Exploded-assembly animation ray-cast (embree) from the verified D-frame model (work/dmD). One encoded file per scene.
  python3 -I make_video.py mesh            # cache the meshes
  python3 -I make_video.py stills          # key frames of every scene -> stills/
  python3 -I make_video.py scenes 0 1 2 .. # render the listed scenes -> scenes/sNN.mp4
"""
import sys, os, json, math, subprocess
import numpy as np
import cv2
from PIL import Image, ImageDraw, ImageFont
import trimesh
from trimesh.ray import ray_pyembree

HERE = '/home/claude/video'
W, H, FPS, SS = 1280, 720, 30, 1.5
RW, RH = int(W * SS), int(H * SS)
FONT_B = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
FONT_R = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'

# ----------------------------------------------------------------------------------------------- meshes


def build_mesh_cache():
    sys.path.insert(0, '/home/claude/scripts')
    import cadlib as C, verify as V
    parts = V.load_parts()
    meta, arrs = [], {}
    for i, p in enumerate(parts):
        small = p['name'].startswith(('CB', 'SB-', 'KEG', 'KES', 'WSS', 'JP'))
        Vv, Ff = C.mesh(p['shape'], 0.05 if small else 0.12, 0.3)
        arrs['V%d' % i] = np.asarray(Vv, np.float64)
        arrs['F%d' % i] = np.asarray(Ff, np.int64)
        meta.append(dict(key=p['key'], name=p['name'], group=p['group']))
    np.savez_compressed(HERE + '/meshes.npz', **arrs)
    json.dump(meta, open(HERE + '/meshes.json', 'w'))
    print('meshed', len(meta), 'parts,', sum(len(arrs['F%d' % i]) for i in range(len(meta))), 'triangles')


def load_meshes():
    meta = json.load(open(HERE + '/meshes.json'))
    z = np.load(HERE + '/meshes.npz')
    P = {}
    for i, m in enumerate(meta):
        k = m['key']
        if k in P:                       # ctx keys repeat: make them unique
            k = '%s#%d' % (k, i)
        P[k] = dict(m, key=k, V=z['V%d' % i], F=z['F%d' % i])
    return P

# ----------------------------------------------------------------------------------------------- look


COL = dict(case=(232, 148, 58), hub=(59, 125, 216), link=(58, 166, 106), motor=(74, 79, 87), yubi=(203, 206, 211),
           gear=(200, 165, 74), brg=(150, 160, 172), bolt=(52, 56, 62), hot=(226, 58, 47), arm=(135, 147, 163), pad=(90, 94, 102),
           cam=(60, 64, 72), shaft=(170, 176, 184))
BG_TOP, BG_BOT = np.array([246, 247, 249.0]), np.array([226, 229, 234.0])


def base_color(p):
    k, n, g = p['key'], p['name'], p['group']
    if k == 'CASE_DM': return COL['case']
    if k == 'HUB': return COL['hub']
    if k == 'LINK': return COL['link']
    if g == 'motor': return COL['motor']
    if g.startswith('ctx'): return COL['arm']
    if n.startswith('GEAKB'): return COL['gear']
    if n.startswith(('MTA', 'WSS')): return COL['brg']
    if n.startswith(('CB', 'SB-', 'KEG', 'KES')): return COL['bolt']
    if n.startswith('SSFR'): return COL['shaft']
    if n.startswith(('PAD', 'RUBBER')): return COL['pad']
    if n.startswith('USB CAMERA'): return COL['cam']
    return COL['yubi']

# ----------------------------------------------------------------------------------------------- ray casting


class Caster:
    def __init__(self, items):
        """items: list of (V, F, color)"""
        Vs, Fs, Cs, off = [], [], [], 0
        for i, (Vv, Ff, col) in enumerate(items):
            Vs.append(Vv); Fs.append(Ff + off); off += len(Vv)
            Cs.append(np.tile(np.asarray(col, np.float32), (len(Ff), 1)))
        self.ok = len(Vs) > 0
        if not self.ok:
            return
        Vv = np.vstack(Vs); Ff = np.vstack(Fs)
        self.col = np.vstack(Cs)
        self.pid = np.concatenate([np.full(len(f), i, np.int32) for i, (_, f, _) in enumerate(items)])
        self.rt = ray_pyembree.RayMeshIntersector(trimesh.Trimesh(Vv, Ff, process=False))
        a = Vv[Ff[:, 0]]
        n = np.cross(Vv[Ff[:, 1]] - a, Vv[Ff[:, 2]] - a)
        self.n = (n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)).astype(np.float32)
        self.a = a

    def cast(self, O, D, f):
        tri = self.rt.intersects_first(O, D)
        hit = tri >= 0
        t = np.full(len(O), np.inf, np.float32)
        th = tri[hit]
        den = self.n[th] @ f
        den = np.where(np.abs(den) < 1e-9, 1e-9, den)
        t[hit] = (np.einsum('ij,ij->i', self.a[th] - O[hit], self.n[th]) / den).astype(np.float32)
        return tri, t


class Camera:
    def __init__(self, center, width, az, el):
        az, el = math.radians(az), math.radians(el)
        c = np.array([math.cos(el) * math.sin(az), math.sin(el), math.cos(el) * math.cos(az)])
        r = np.cross([0, 1.0, 0], c); r /= np.linalg.norm(r)
        u = np.cross(c, r)
        self.f, self.r, self.u = -c, r, u
        hh = width * RH / RW
        xs = (np.arange(RW) + 0.5) / RW * width - width / 2
        ys = hh / 2 - (np.arange(RH) + 0.5) / RH * hh
        X, Y = np.meshgrid(xs, ys)
        self.O = (np.asarray(center, float) + 600.0 * c)[None, :] + X.reshape(-1, 1) * r + Y.reshape(-1, 1) * u
        self.D = np.ascontiguousarray(np.broadcast_to(self.f, self.O.shape))
        l = 0.55 * c + 0.65 * u - 0.5 * r
        self.light = (l / np.linalg.norm(l)).astype(np.float32)
        self.view = c.astype(np.float32)


_bg = None


def background():
    global _bg
    if _bg is None:
        g = np.linspace(0, 1, RH)[:, None, None]
        _bg = np.broadcast_to(BG_TOP * (1 - g) + BG_BOT * g, (RH, RW, 3)).astype(np.float32).copy()
    return _bg


def shade(casters, cam):
    """casters: list of Caster. Returns float32 RGB image (RH, RW, 3) at render size, with outlines."""
    N = RW * RH
    best_t = np.full(N, np.inf, np.float32)
    col = np.zeros((N, 3), np.float32)
    nrm = np.zeros((N, 3), np.float32)
    pid = np.full(N, -1, np.int32)
    base = 0
    for cs in casters:
        if not cs.ok:
            continue
        tri, t = cs.cast(cam.O, cam.D, cam.f)
        m = t < best_t
        tm = tri[m]
        best_t[m] = t[m]; col[m] = cs.col[tm]; nrm[m] = cs.n[tm]; pid[m] = cs.pid[tm] + base
        base += 100000
    hit = pid >= 0
    k = 0.30 + 0.38 * np.abs(nrm @ cam.view) + 0.42 * np.clip(nrm @ cam.light, 0, 1) + 0.10 * np.clip(-(nrm @ cam.light), 0, 1)
    img = background().reshape(-1, 3).copy()
    img[hit] = col[hit] * k[hit, None]
    img = img.reshape(RH, RW, 3)
    pid2 = pid.reshape(RH, RW)
    d2 = np.where(np.isfinite(best_t), best_t, 1e6).reshape(RH, RW)
    e = np.zeros((RH, RW), bool)
    e[:, 1:] |= (pid2[:, 1:] != pid2[:, :-1]) | (np.abs(d2[:, 1:] - d2[:, :-1]) > 1.6)
    e[1:, :] |= (pid2[1:, :] != pid2[:-1, :]) | (np.abs(d2[1:, :] - d2[:-1, :]) > 1.6)
    img[e] *= 0.32
    return img


def finish(img, overlay):
    small = cv2.resize(np.clip(img, 0, 255).astype(np.uint8), (W, H), interpolation=cv2.INTER_AREA)
    if overlay is not None:
        a = overlay[:, :, 3:4].astype(np.float32) / 255.0
        small = (small.astype(np.float32) * (1 - a) + overlay[:, :, :3].astype(np.float32) * a).astype(np.uint8)
    return small

# ----------------------------------------------------------------------------------------------- overlay


def make_overlay(step, title, detail, legend=True, hot_label='いま締めるねじ'):
    im = Image.new('RGBA', (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    d.rectangle([0, H - 132, W, H], fill=(255, 255, 255, 232))
    d.rectangle([0, H - 132, W, H - 130], fill=(40, 44, 52, 255))
    fb = ImageFont.truetype(FONT_B, 38, index=0)
    fr = ImageFont.truetype(FONT_R, 27, index=0)
    fs = ImageFont.truetype(FONT_R, 19, index=0)
    x = 48
    if step:
        d.ellipse([x, H - 112, x + 52, H - 60], fill=(40, 44, 52, 255))
        fn = ImageFont.truetype(FONT_B, 32, index=0)
        tw = d.textlength(step, font=fn)
        d.text((x + 26 - tw / 2, H - 109), step, font=fn, fill=(255, 255, 255, 255))
        x += 72
    d.text((x, H - 115), title, font=fb, fill=(24, 27, 33, 255))
    d.text((x, H - 58), detail, font=fr, fill=(62, 68, 80, 255))
    if legend:
        items = [(COL['case'], 'CASE_DM4310'), (COL['hub'], 'MOTOR HUB'), (COL['link'], 'LINK_J7'), (COL['hot'], hot_label)]
        lx = 28
        for c, t in items:
            d.rounded_rectangle([lx, 24, lx + 18, 42], 4, fill=c + (255,))
            d.text((lx + 26, 19), t, font=fs, fill=(50, 55, 66, 255))
            lx += 26 + d.textlength(t, font=fs) + 26
    return np.asarray(im)

# ----------------------------------------------------------------------------------------------- script


def ease(s):
    s = min(max(s, 0.0), 1.0)
    return 1 - (1 - s) ** 3


FINGER_EXTRA = ('SHAFT_R', 'BRG_R', 'WSH_R')
UPPER = ('NAUO20', 'NAUO21', 'NAUO44', 'NAUO45', 'NAUO16', 'NAUO17', 'NAUO24', 'NAUO26')
UPPER_BOLTS = ('NAUO37', 'NAUO38', 'NAUO39')
CASE_INS = ('NAUO28', 'NAUO29', 'NAUO30')
RB = tuple('RB%d' % i for i in range(1, 7))
SBS = ('SB1', 'SB2')
SBL = ('SB3', 'SB4', 'SB5', 'SB6')
JB = ('JB1', 'JB2', 'JB3')


def groups(P):
    fingers = tuple(k for k, p in P.items() if p['group'] == 'yubi_keep' and k not in UPPER + UPPER_BOLTS + CASE_INS) + FINGER_EXTRA
    arm = tuple(k for k, p in P.items() if p['group'].startswith('ctx'))
    return fingers, arm


def scene_list(P):
    fingers, arm = groups(P)
    up = np.array([0, 1.0, 0])
    S = []
    everything = tuple(P.keys())
    # each move: (keys, start offset vector, t0, t1, hot?)
    S.append(dict(name='title', dur=3.6, cam=dict(center=(-14, 22, 36), width=440, az=(-66, -44), el=36), static=everything, moves=[],
                  step='', title='YUBI × DM-J4310 × OpenArm 2.0 の締結', detail='下から順に組み上げながら、どのねじで何を止めているかを見ます'))
    S.append(dict(name='hub', dur=7.0, cam=dict(center=(-16, 8, 70), width=170, az=-50, el=40), static=('MOTOR',),
                  moves=[(('HUB',), 75 * up, 0.3, 1.7, False), (RB, 55 * up, 2.1, 3.5, True)],
                  step='1', title='ハブ → モータのロータ', detail='CBSTNR3-8 ×6 をロータの M3（PCD27）へ。ねじ込み 4.5 mm'))
    S.append(dict(name='case', dur=7.4, cam=dict(center=(-10, 22, 86), width=200, az=18, el=66), static=('MOTOR', 'HUB') + RB,
                  moves=[(('CASE_DM',) + CASE_INS, 85 * up, 0.3, 1.9, False), (SBS, 60 * up, 2.4, 3.8, True)],
                  step='2', title='CASE → モータのステータ（前側 2 本）', detail='CASE の床を内側から CBSTNR3-8 ×2。ねじ込み 4.0 mm'))
    # the key sits on the hub shaft at radius 4 in direction (-0.833, 0, 0.553): it goes in first, sideways, then the gear slides over it
    key_in = 26 * np.array([-0.833, 0, 0.553]) + 12 * up
    S.append(dict(name='gear', dur=9.6, cam=dict(center=(-17, 15, 70), width=118, az=-62, el=52), static=('MOTOR', 'HUB', 'CASE_DM') + RB + CASE_INS + SBS,
                  moves=[(('KEY3',), key_in, 0.4, 2.0, True), (('GEAR3',), 70 * up, 3.2, 5.0, False)],
                  xray=dict(t0=6.2, t1=6.9, ghost=('GEAR3',)), hot_label='いま入れるキー',
                  step='3', title='追加ギア → ハブの軸', detail='先に KEG3-8 キーを軸の溝へ → ギアの溝を合わせて差す。止めねじ M4 は後ろの穴から'))
    placed = ('MOTOR', 'HUB', 'CASE_DM', 'GEAR3', 'KEY3') + RB + CASE_INS + SBS
    S.append(dict(name='fingers', dur=6.4, cam=dict(center=(0, 22, 100), width=300, az=-50, el=42), static=placed,
                  moves=[(fingers, 95 * up, 0.3, 2.2, False)],
                  step='4', title='指まわり（元の YUBI のまま）', detail='R 指軸を L と同じ軸にして、下側にベアリングを 1 個追加'))
    placed = placed + fingers
    S.append(dict(name='upper', dur=7.2, cam=dict(center=(0, 30, 100), width=300, az=-50, el=42), static=placed,
                  moves=[(UPPER, 90 * up, 0.3, 2.0, False), (UPPER_BOLTS, 60 * up, 2.4, 3.8, True)],
                  step='5', title='UPPER PLATE → CASE', detail='CB2.5-15 ×3 を CASE のインサートへ（元と同じ 3 か所）'))
    placed = placed + UPPER + UPPER_BOLTS
    S.append(dict(name='link', dur=10.5, cam=dict(center=(-8, 24, 66), width=215, az=-58, el=48), static=placed,
                  moves=[(('WSH_HUB', 'BRG_HUB'), 55 * up, 0.3, 1.5, False), (('LINK',), 80 * up, 1.2, 2.8, False), (SBL, 70 * up, 3.2, 4.8, True)],
                  xray=dict(t0=6.0, t1=6.7, ghost=('CASE_DM', 'LINK', 'NAUO20', 'NAUO21', 'GEAR3', 'NAUO8', 'NAUO10', 'NAUO22', 'NAUO12', 'NAUO14')),
                  step='6', title='LINK_J7 + CASE → ステータ（後ろ側 4 本）', detail='CBE3-30 ×4 が LINK と CASE を貫通して共締め。ねじ込み 4.3 mm'))
    placed = placed + ('WSH_HUB', 'BRG_HUB', 'LINK') + SBL
    S.append(dict(name='wrist', dur=7.6, cam=dict(center=(-6, 34, 30), width=380, az=-50, el=44), static=placed,
                  moves=[(arm, np.array([0, -75.0, -30.0]), 0.3, 2.2, False), (JB, 60 * up, 2.6, 4.0, True)],
                  step='7', title='LINK_J7 → OpenArm の joint_B', detail='純正の CBE3-10 ×3。ねじ込み 7 mm、15 mm 溝で回り止め'))
    S.append(dict(name='end', dur=4.4, cam=dict(center=(-14, 22, 36), width=440, az=(-44, -68), el=36), static=everything, moves=[],
                  step='', title='完成', detail='一覧は docs/ASSEMBLY.md の「締結一覧」。CAD 上の確認で、実機は未検証'))
    return S


def caster_for(P, keys, hot=(), offset=None):
    items = []
    for k in keys:
        p = P[k]
        Vv = p['V'] if offset is None else p['V'] + offset
        items.append((Vv, p['F'], COL['hot'] if k in hot else base_color(p)))
    return Caster(items)


def scene_frames(P, sc, only=None):
    """Yield (frame_index, uint8 frame). only: iterable of times (s) -> render just those frames."""
    n = int(round(sc['dur'] * FPS))
    overlay = make_overlay(sc['step'], sc['title'], sc['detail'], hot_label=sc.get('hot_label', 'いま締めるねじ'))
    cam_spec = sc['cam']
    orbit = isinstance(cam_spec['az'], tuple)
    hot_all = tuple(k for mv in sc['moves'] if mv[4] for k in mv[0])
    moving_keys = set(k for mv in sc['moves'] for k in mv[0])
    static = caster_for(P, [k for k in sc['static'] if k not in moving_keys])
    cam = None if orbit else Camera(cam_spec['center'], cam_spec['width'], cam_spec['az'], cam_spec['el'])
    frames = range(n) if only is None else sorted(set(min(n - 1, int(round(t * FPS))) for t in only))
    last_sig, last_img = None, None
    xr = sc.get('xray')
    xr_img = None
    for i in frames:
        t = i / FPS
        if orbit:
            a0, a1 = cam_spec['az']
            s = i / max(n - 1, 1)
            cam = Camera(cam_spec['center'], cam_spec['width'], a0 + (a1 - a0) * (0.5 - 0.5 * math.cos(math.pi * s)), cam_spec['el'])
            sig = ('orbit', i)
        else:
            sig = tuple(round(ease((t - mv[2]) / (mv[3] - mv[2])), 5) if t >= mv[2] else -1 for mv in sc['moves'])
        if sig != last_sig:
            movers = []
            for mv in sc['moves']:
                if t < mv[2]:
                    continue                                   # not on screen yet
                s = ease((t - mv[2]) / (mv[3] - mv[2]))
                movers.append(caster_for(P, mv[0], hot=hot_all, offset=np.asarray(mv[1], float) * (1 - s)))
            last_img = shade([static] + movers, cam)
            last_sig = sig
        img = last_img
        if xr and t >= xr['t0']:
            if xr_img is None:
                keys = [k for k in list(sc['static']) + [k for mv in sc['moves'] for k in mv[0]] if k not in xr['ghost']]
                bare = shade([caster_for(P, keys, hot=hot_all)], cam)
                xr_img = 0.72 * bare + 0.28 * last_img
            a = min(1.0, (t - xr['t0']) / (xr['t1'] - xr['t0']))
            img = (1 - a) * last_img + a * xr_img
        yield i, finish(img, overlay)


def render_scene(P, idx, sc):
    os.makedirs(HERE + '/scenes', exist_ok=True)
    out = HERE + '/scenes/s%02d.mp4' % idx
    tmp = HERE + '/scenes/s%02d.part.mp4' % idx
    cmd = ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', '%dx%d' % (W, H), '-r', str(FPS), '-i', '-',
           '-c:v', 'libx264', '-crf', '18', '-preset', 'veryfast', '-pix_fmt', 'yuv420p', '-r', str(FPS), tmp]
    pr = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    for i, fr in scene_frames(P, sc):
        pr.stdin.write(fr.tobytes())
    pr.stdin.close()
    if pr.wait() == 0:
        os.replace(tmp, out)
        print('scene', idx, sc['name'], 'done', flush=True)
    else:
        print('scene', idx, 'ffmpeg failed', flush=True)


if __name__ == '__main__':
    mode = sys.argv[1]
    if mode == 'mesh':
        build_mesh_cache()
    else:
        P = load_meshes()
        S = scene_list(P)
        if mode == 'stills':
            os.makedirs(HERE + '/stills', exist_ok=True)
            want = [int(a) for a in sys.argv[2:]] or range(len(S))
            for idx in want:
                sc = S[idx]
                times = [sc['dur'] - 0.1] + [0.5 * (mv[2] + mv[3]) for mv in sc['moves'][-1:]]
                for i, fr in scene_frames(P, sc, only=times):
                    Image.fromarray(fr).save(HERE + '/stills/s%02d_f%03d.jpg' % (idx, i), quality=90)
                print('stills', idx, sc['name'], flush=True)
        elif mode == 'at':                                         # at <scene> t1 t2 ..  -> stills at those times
            os.makedirs(HERE + '/stills', exist_ok=True)
            idx = int(sys.argv[2])
            for i, fr in scene_frames(P, S[idx], only=[float(a) for a in sys.argv[3:]]):
                Image.fromarray(fr).save(HERE + '/stills/s%02d_f%03d.jpg' % (idx, i), quality=90)
        elif mode == 'scenes':
            for a in sys.argv[2:]:
                render_scene(P, int(a), S[int(a)])
