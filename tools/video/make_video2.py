"""Tear-down + build walkthrough for the YUBI x DM-J4310 x OpenArm 2.0 gripper, with a parts list on the right.

Left: ray-cast 3D view (embree) of the verified D-frame model. Right: the parts list; the rows used in the current step are
highlighted. First the stock OpenArm gripper and the original YUBI are taken apart, then the new gripper is put together.

  python3 -I make_video2.py mesh              # cache the extra meshes (original YUBI parts that are dropped, stock OpenArm gripper)
  python3 -I make_video2.py at <scene> t1 ..  # stills of one scene at the given times -> stills2/
  python3 -I make_video2.py scenes 0 1 2 ..   # render the listed scenes -> scenes2/sNN.mp4
  python3 -I make_video2.py list              # scene names and durations
"""
import sys, os, json, math, subprocess
import numpy as np
from PIL import Image, ImageDraw, ImageFont
sys.path.insert(0, '/home/claude/video')
import make_video as MV

HERE = '/home/claude/video'
FW, FH, FPS = 1280, 720, 30
VW, VH = 880, 588                      # 3D viewport; caption band below it, parts list to the right
MV.W, MV.H = VW, VH
MV.RW, MV.RH = int(VW * 1.5), int(VH * 1.5)
MV._bg = None
UNUSED = (192, 150, 138)               # parts that are not used in the new gripper
INK, SUB = (24, 27, 33), (92, 98, 110)

# ----------------------------------------------------------------------------------------------- meshes


def build_extra():
    sys.path.insert(0, '/home/claude/scripts')
    import cadlib as C, build_ocp as B
    meta, arrs = [], {}

    def add(key, name, group, shape, flag=''):
        small = name.startswith(('CB', 'SB-', 'KE', 'WSS', 'JP', 'SCB', 'MSG', 'XDS'))
        Vv, Ff = C.mesh(shape, 0.05 if small else 0.15, 0.35)
        i = len(meta)
        arrs['V%d' % i] = np.asarray(Vv, np.float64); arrs['F%d' % i] = np.asarray(Ff, np.int64)
        meta.append(dict(key=key, name=name, group=group, flag=flag))

    for it in json.load(open(B.YC + '/index.json')):
        if it['inst'] in B.DROP:
            add('Y:' + it['inst'], it['name'], 'yubi_drop', B.yubiD(it['inst']))
    T = B.w2d_trsf()
    k = 0
    for it in json.load(open(B.OC + '/index.json')):
        nm, bb = it['name'], it['bbox']
        if it['group'] != 'end-efector_v2.0' or nm.startswith('end-efector_J7_joint_B') or (nm.startswith('CBE3-8') and bb[1] > 240):
            continue                                            # joint_B and its six bolts stay on the arm (already in the main cache)
        flag = 'jointA_bolt' if (nm.startswith('CBE3-10') and bb[1] > 240) else ''
        add('S%03d' % k, nm, 'stock', C.transformed(B.rd('%s/%s' % (B.OC, it['file'])), T), flag)
        k += 1
    np.savez_compressed(HERE + '/meshes_extra.npz', **arrs)
    json.dump(meta, open(HERE + '/meshes_extra.json', 'w'))
    print('extra meshes:', len(meta), 'parts,', sum(len(arrs['F%d' % i]) for i in range(len(meta))), 'triangles')


def load_all():
    P = MV.load_meshes()
    meta = json.load(open(HERE + '/meshes_extra.json'))
    z = np.load(HERE + '/meshes_extra.npz')
    for i, m in enumerate(meta):
        P[m['key']] = dict(m, V=z['V%d' % i], F=z['F%d' % i])
    return P


def color_of(p):
    if p['group'] in ('yubi_drop', 'stock'):
        return MV.COL['bolt'] if p['name'].startswith(('CB', 'SCB', 'MSG')) else UNUSED
    return MV.base_color(p)


def caster(P, keys, hot=(), offset=None):
    items = []
    for k in keys:
        p = P[k]
        items.append((p['V'] if offset is None else p['V'] + offset, p['F'], MV.COL['hot'] if k in hot else color_of(p)))
    return MV.Caster(items)

# ----------------------------------------------------------------------------------------------- parts list (right panel)

C_ARM = MV.COL['arm']
ROWS = [
    ('h', '新しく作る', None, None),
    ('case', 'CASE_DM4310', 'モータとギアの箱（印刷）', MV.COL['case']),
    ('hub', 'MOTOR HUB', 'ロータ→追加ギア（切削）', MV.COL['hub']),
    ('link', 'LINK_J7', '手首への取付板（切削）', MV.COL['link']),
    ('h', '買う', None, None),
    ('motor', 'DM-J4310-2EC', '駆動', MV.COL['motor']),
    ('gear3', '追加ギア GEAKB ×1', 'モータ→R指ギア', MV.COL['gear']),
    ('key', 'キー KES3-8 ×1', 'ハブとギアの回り止め', MV.COL['bolt']),
    ('shaftR', 'R軸 SSFRHQ8 ×1', 'R指の軸', MV.COL['shaft']),
    ('brg', 'MTA05-13ZZ ×2', 'R軸の下・ハブ先端', MV.COL['brg']),
    ('wsh', 'WSSAB10-5-1 ×2', 'ベアリングとの隙間', MV.COL['brg']),
    ('cbstnr', 'CBSTNR3-8 ×8', 'ハブ6・CASE床2', MV.COL['bolt']),
    ('cbe30', 'CBE3-30 ×4', 'LINK+CASE→ステータ', MV.COL['bolt']),
    ('sb26', 'SB-264040 ×3', 'CASEのねじ受け', (196, 160, 60)),
    ('h', '流用する（元のYUBI・OpenArm）', None, None),
    ('upper', 'UPPER PLATE+カメラ', '上ぶた。カメラはそのまま', MV.COL['yubi']),
    ('fingers', '指・ギア2・L軸', '指まわり一式', MV.COL['yubi']),
    ('brgold', 'ベアリング3・キー2', '軸受けと回り止め', MV.COL['brg']),
    ('cb25', 'CB2.5-15 ×3', 'UPPER PLATE→CASE', MV.COL['bolt']),
    ('jointB', 'joint_B（腕に残す）', 'LINKの受け', C_ARM),
    ('cbe10', 'CBE3-10 ×3', 'LINK→joint_B', MV.COL['bolt']),
    ('h', '使わない（保管）', None, None),
    ('stock', '純正グリッパー本体', '', UNUSED),
    ('flange', 'ロボット側フランジ', '', UNUSED),
    ('dxl', 'Dynamixel・元のCASE', '', UNUSED),
]


REUSE = ('upper', 'fingers', 'brgold', 'cb25', 'cbe10')


def font(bold, size):
    return ImageFont.truetype(MV.FONT_B if bold else MV.FONT_R, size, index=0)


def fit(d, text, bold, size, maxw):
    f = font(bold, size)
    while d.textlength(text, font=f) > maxw and size > 11:
        size -= 1; f = font(bold, size)
    return f


def chrome(sc):
    """Everything except the 3D view: caption band, legend, parts list. RGBA, transparent over the viewport."""
    im = Image.new('RGBA', (FW, FH), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    # ---- caption band
    d.rectangle([0, VH, VW, FH], fill=(255, 255, 255, 255))
    d.rectangle([0, VH, VW, VH + 2], fill=(40, 44, 52, 255))
    x = 28
    if sc['step']:
        tag = sc['step']
        ft = font(True, 22)
        tw = d.textlength(tag, font=ft)
        colr = (176, 92, 60) if tag.startswith('分解') else (40, 44, 52)
        d.rounded_rectangle([x, VH + 22, x + tw + 28, VH + 62], 20, fill=colr + (255,))
        d.text((x + 14, VH + 24), tag, font=ft, fill=(255, 255, 255, 255))
        x += tw + 44
    ft = fit(d, sc['title'], True, 34, VW - x - 20)
    d.text((x, VH + 16), sc['title'], font=ft, fill=INK + (255,))
    fd = fit(d, sc['detail'], False, 23, VW - 56)
    d.text((28, VH + 78), sc['detail'], font=fd, fill=(62, 68, 80, 255))
    # ---- legend
    fs = font(False, 16)
    lx = 18
    for c, t in ((MV.COL['case'], 'CASE'), (MV.COL['hub'], 'HUB'), (MV.COL['link'], 'LINK'), (UNUSED, '使わない部品'), (MV.COL['hot'], sc.get('hot_label', 'いま回すねじ'))):
        d.rounded_rectangle([lx, 16, lx + 15, 31], 3, fill=c + (255,))
        d.text((lx + 21, 11), t, font=fs, fill=(50, 55, 66, 255))
        lx += 21 + d.textlength(t, font=fs) + 18
    # ---- parts list
    px = VW
    d.rectangle([px, 0, FW, FH], fill=(247, 248, 250, 255))
    d.rectangle([px, 0, px + 2, FH], fill=(40, 44, 52, 255))
    d.text((px + 18, 12), '部品リスト', font=font(True, 24), fill=INK + (255,))
    ph = sc['panel'].get('phase', '')
    if ph:
        fp = font(True, 15)
        tw = d.textlength(ph, font=fp)
        d.rounded_rectangle([FW - tw - 36, 16, FW - 14, 42], 13, fill=((176, 92, 60) if 'バラす' in ph else (40, 44, 52)) + (255,))
        d.text((FW - tw - 25, 18), ph, font=fp, fill=(255, 255, 255, 255))
    now, ok, out = set(sc['panel'].get('now', ())), set(sc['panel'].get('ok', ())), set(sc['panel'].get('out', ()))
    if '組む' in ph:
        out |= {'stock', 'flange', 'dxl'}                      # set aside during the tear-down
    y = 54
    for rid, name, use, col in ROWS:
        if rid == 'h':
            y += 5
            d.rectangle([px + 12, y, FW - 12, y + 22], fill=(226, 229, 235, 255))
            d.text((px + 20, y + 1), name, font=font(True, 14), fill=(70, 76, 90, 255))
            y += 26
            continue
        hi = rid in now
        if hi:
            d.rounded_rectangle([px + 10, y - 1, FW - 10, y + 23], 5, fill=(255, 236, 196, 255), outline=(226, 148, 40, 255), width=2)
        dim = (rid in ok or rid in out) and not hi
        d.rounded_rectangle([px + 20, y + 4, px + 34, y + 18], 3, fill=col + (255,))
        tcol = (150, 155, 165) if dim else INK
        fn = fit(d, name, True, 16, 178)
        d.text((px + 42, y - 1), name, font=fn, fill=tcol + (255,))
        if rid in out and not hi:
            use = '外した（流用）' if rid in REUSE else '外した'
        elif rid in ok and not hi:
            d.text((FW - 30, y - 2), '✓', font=font(True, 17), fill=(58, 150, 96, 255))
        if use:
            fu = fit(d, use, False, 13, 142)
            d.text((px + 222, y + 2), use, font=fu, fill=((150, 155, 165) if dim else SUB) + (255,))
        y += 25
    return np.asarray(im)

# ----------------------------------------------------------------------------------------------- script


def scene_list(P):
    up = np.array([0, 1.0, 0]); back = np.array([0, 0, -1.0])
    keep = tuple(k for k, p in P.items() if p['group'] == 'yubi_keep')
    arm = tuple(k for k, p in P.items() if p['group'].startswith('ctx'))
    stock = tuple(k for k, p in P.items() if p['group'] == 'stock' and p.get('flag') != 'jointA_bolt')
    stock_bolts = tuple(k for k, p in P.items() if p.get('flag') == 'jointA_bolt')
    Y = lambda *ns: tuple('Y:NAUO%d' % n for n in ns)
    flange_bolts = Y(69, 70, 71, 72)
    flange = Y(73, 74, 75, 76, 77, 78, 79, 80, 81, 82, 83, 84, 85, 35, 36)
    UPPER, UPB, INS = MV.UPPER, MV.UPPER_BOLTS, MV.CASE_INS
    fingers_keep = tuple(k for k in keep if k not in UPPER + UPB + INS)
    rest = Y(1, 2, 3, 4, 25, 27, 31, 32, 33, 34, *range(50, 63)) + INS
    yubi_all = keep + flange_bolts + flange + Y(1, 2, 3, 4, 25, 27, 31, 32, 33, 34, *range(50, 63))
    fingers_new = fingers_keep + MV.FINGER_EXTRA
    everything = tuple(k for k, p in P.items() if p['group'] not in ('yubi_drop', 'stock'))
    RB, SBS, SBL, JB = MV.RB, MV.SBS, MV.SBL, MV.JB
    reuse = ('upper', 'fingers', 'brgold', 'cb25', 'jointB', 'cbe10')
    S = []

    def add(**kw):
        S.append(kw)

    add(name='title', dur=4.0, cam=dict(center=(-14, 22, 36), width=430, az=(-66, -44), el=34), static=everything, moves=[],
        step='', title='YUBI を DM-J4310 で OpenArm 2.0 に付ける', detail='元の部品をバラして、流用する部品と新しい部品で組み直します。右は部品リスト',
        panel=dict(phase=''))
    # ------------------------------------------------------------------ tear-down
    add(name='d_openarm', dur=7.4, cam=dict(center=(0, 26, 62), width=400, az=-52, el=36), static=arm,
        moves=[(stock_bolts, 60 * up, 0.5, 1.9, True, 'out'), (stock, np.array([0, 85.0, 45.0]), 2.5, 4.6, False, 'out')],
        step='分解 1', title='OpenArm の純正グリッパーを外す', detail='ケーブルを抜き、joint_A の CBE3-10 ×3 を抜いて上に外す。joint_B は腕に残す',
        panel=dict(phase='① バラす', now=('cbe10', 'jointB', 'stock')))
    add(name='d_flange', dur=6.4, cam=dict(center=(0, 14, 96), width=330, az=-138, el=30), static=tuple(k for k in yubi_all if k not in flange_bolts + flange),
        moves=[(flange_bolts, 45 * back, 0.5, 1.8, True, 'out'), (flange, 85 * back, 2.3, 3.9, False, 'out')],
        step='分解 2', title='YUBI のロボット側フランジを外す', detail='後ろの CBE3-8 ×4 を抜く。フランジとブラケットは使わない',
        panel=dict(phase='① バラす', now=('flange',), out=('cbe10', 'stock')))
    st = tuple(k for k in yubi_all if k not in flange_bolts + flange)
    add(name='d_upper', dur=7.0, cam=dict(center=(0, 44, 100), width=320, az=-50, el=42), static=tuple(k for k in st if k not in UPPER + UPB),
        moves=[(UPB, 50 * up, 0.5, 1.9, True, 'out'), (UPPER, 62 * up, 2.4, 4.2, False, 'out')],
        step='分解 3', title='UPPER PLATE をカメラごと外す', detail='CB2.5-15 ×3 を抜いて上へ。カメラ・ベアリング 2 個は付けたまま流用',
        panel=dict(phase='① バラす', now=('upper', 'cb25'), out=('cbe10', 'stock', 'flange')))
    st = tuple(k for k in st if k not in UPPER + UPB)
    add(name='d_fingers', dur=6.2, cam=dict(center=(0, 40, 100), width=320, az=-50, el=42), static=tuple(k for k in st if k not in fingers_keep),
        moves=[(fingers_keep, 70 * up, 0.5, 2.6, False, 'out')],
        step='分解 4', title='指まわりを上に抜く', detail='指・ギア 2 枚・L 軸・下のベアリング・キーをまとめて流用。R ギアは軸から抜く',
        panel=dict(phase='① バラす', now=('fingers', 'brgold'), out=('cbe10', 'stock', 'flange', 'upper', 'cb25')))
    add(name='d_rest', dur=5.4, cam=dict(center=(-4, -8, 92), width=290, az=-50, el=36), static=(),
        moves=[(rest, np.array([0, -35.0, 0]), 2.2, 3.8, False, 'out')],
        step='分解 5', title='残りは使わない', detail='Dynamixel・BRACKET・GEAR SHAFT・元の CASE は外したまま保管',
        panel=dict(phase='① バラす', now=('dxl',), out=('cbe10', 'stock', 'flange', 'upper', 'cb25', 'fingers', 'brgold')))
    # ------------------------------------------------------------------ build
    ph = '② 組む'
    add(name='hub', dur=7.0, cam=dict(center=(-16, 8, 70), width=170, az=-50, el=40), static=('MOTOR',),
        moves=[(('HUB',), 75 * up, 0.3, 1.7, False, 'in'), (RB, 55 * up, 2.1, 3.5, True, 'in')],
        step='組立 1', title='ハブ → モータのロータ', detail='CBSTNR3-8 ×6 をロータの M3（PCD27）へ。ねじ込み 4.5 mm。頭はフランジの段に座る',
        panel=dict(phase=ph, now=('hub', 'motor', 'cbstnr')))
    add(name='case', dur=7.4, cam=dict(center=(-10, 22, 86), width=200, az=18, el=66), static=('MOTOR', 'HUB') + RB,
        moves=[(('CASE_DM',) + INS, 85 * up, 0.3, 1.9, False, 'in'), (SBS, 60 * up, 2.4, 3.8, True, 'in')],
        step='組立 2', title='CASE → モータのステータ（前側 2 本）', detail='インサート 3 個を入れた CASE の床を、内側から CBSTNR3-8 ×2 で止める。ねじ込み 4.0 mm',
        panel=dict(phase=ph, now=('case', 'cbstnr', 'sb26'), ok=('hub', 'motor')))
    key_in = 26 * np.array([-0.833, 0, 0.553]) + 12 * up
    placed = ('MOTOR', 'HUB', 'CASE_DM') + RB + INS + SBS
    add(name='gear', dur=9.6, cam=dict(center=(-17, 15, 70), width=118, az=-62, el=52), static=placed,
        moves=[(('KEY3',), key_in, 0.4, 2.0, True, 'in'), (('GEAR3',), 70 * up, 3.2, 5.0, False, 'in')],
        xray=dict(t0=6.2, t1=6.9, ghost=('GEAR3',)), hot_label='いま入れるキー',
        step='組立 3', title='追加ギア → ハブの軸', detail='KES3-8 キーを閉じた溝に入れ、ギアの溝を合わせて差す。止めねじ M4 は CASE 後ろの穴から',
        panel=dict(phase=ph, now=('gear3', 'key'), ok=('hub', 'motor', 'case', 'cbstnr', 'sb26')))
    placed += ('GEAR3', 'KEY3')
    add(name='fingers', dur=6.4, cam=dict(center=(0, 22, 100), width=300, az=-50, el=42), static=placed,
        moves=[(fingers_new, 95 * up, 0.3, 2.2, False, 'in')],
        step='組立 4', title='指まわりを戻す', detail='R 指は新しい軸 SSFRHQ8 に。その下にベアリングとワッシャを 1 個ずつ追加',
        panel=dict(phase=ph, now=('fingers', 'brgold', 'shaftR', 'brg', 'wsh'), ok=('hub', 'motor', 'case', 'cbstnr', 'sb26', 'gear3', 'key')))
    placed += fingers_new
    add(name='upper', dur=7.2, cam=dict(center=(0, 30, 100), width=300, az=-50, el=42), static=placed,
        moves=[(UPPER, 90 * up, 0.3, 2.0, False, 'in'), (UPB, 60 * up, 2.4, 3.8, True, 'in')],
        step='組立 5', title='UPPER PLATE → CASE', detail='CB2.5-15 ×3 を CASE のインサートへ。位置は元と同じなのでカメラの見え方は変わらない',
        panel=dict(phase=ph, now=('upper', 'cb25'), ok=('hub', 'motor', 'case', 'cbstnr', 'sb26', 'gear3', 'key', 'fingers', 'brgold', 'shaftR')))
    placed += UPPER + UPB
    add(name='link', dur=10.5, cam=dict(center=(-8, 33, 62), width=228, az=-58, el=48), static=placed,
        moves=[(('WSH_HUB', 'BRG_HUB'), 55 * up, 0.3, 1.5, False, 'in'), (('LINK',), 80 * up, 1.2, 2.8, False, 'in'), (SBL, 70 * up, 3.2, 4.8, True, 'in')],
        xray=dict(t0=6.0, t1=6.7, ghost=('CASE_DM', 'LINK', 'NAUO20', 'NAUO21', 'GEAR3', 'NAUO8', 'NAUO10', 'NAUO22', 'NAUO12', 'NAUO14')),
        step='組立 6', title='LINK_J7 + CASE → ステータ（後ろ側 4 本）', detail='ハブ先端にワッシャとベアリング。CBE3-30 ×4 が LINK と CASE を貫通して共締め。ねじ込み 4.3 mm',
        panel=dict(phase=ph, now=('link', 'cbe30', 'brg', 'wsh'), ok=('hub', 'motor', 'case', 'cbstnr', 'sb26', 'gear3', 'key', 'fingers', 'brgold', 'shaftR', 'upper', 'cb25')))
    placed += ('WSH_HUB', 'BRG_HUB', 'LINK') + SBL
    done = ('hub', 'motor', 'case', 'cbstnr', 'sb26', 'gear3', 'key', 'fingers', 'brgold', 'shaftR', 'upper', 'cb25', 'link', 'cbe30', 'brg', 'wsh')
    add(name='wrist', dur=7.6, cam=dict(center=(-6, 34, 30), width=380, az=-50, el=44), static=placed,
        moves=[(arm, np.array([0, -75.0, -30.0]), 0.3, 2.2, False, 'in'), (JB, 60 * up, 2.6, 4.0, True, 'in')],
        step='組立 7', title='LINK_J7 → OpenArm の joint_B', detail='外しておいた CBE3-10 ×3 で止める。ねじ込み 7 mm、15 mm 溝で回り止め',
        panel=dict(phase=ph, now=('jointB', 'cbe10'), ok=done))
    add(name='end', dur=4.6, cam=dict(center=(-14, 22, 36), width=430, az=(-44, -68), el=34), static=everything, moves=[],
        step='', title='完成', detail='締結の一覧は docs/ASSEMBLY.md。CAD 上の確認で、実機ではまだ組んでいません',
        panel=dict(phase=ph, ok=done + ('jointB', 'cbe10')))
    return S


def scene_frames(P, sc, only=None):
    n = int(round(sc['dur'] * FPS))
    ch = chrome(sc)
    alpha = ch[:, :, 3:4].astype(np.float32) / 255.0
    chrgb = ch[:, :, :3].astype(np.float32)
    cs = sc['cam']
    orbit = isinstance(cs['az'], tuple)
    hot = tuple(k for mv in sc['moves'] if mv[4] for k in mv[0])
    moving = set(k for mv in sc['moves'] for k in mv[0])
    static = caster(P, [k for k in sc['static'] if k not in moving])
    cam = None if orbit else MV.Camera(cs['center'], cs['width'], cs['az'], cs['el'])
    frames = range(n) if only is None else sorted(set(min(n - 1, int(round(t * FPS))) for t in only))
    last_sig, last_img, xr_img = None, None, None
    xr = sc.get('xray')
    base = np.zeros((FH, FW, 3), np.float32)
    for i in frames:
        t = i / FPS
        if orbit:
            a0, a1 = cs['az']
            s = i / max(n - 1, 1)
            cam = MV.Camera(cs['center'], cs['width'], a0 + (a1 - a0) * (0.5 - 0.5 * math.cos(math.pi * s)), cs['el'])
            sig = ('orbit', i)
        else:
            sig = tuple((round(MV.ease((t - mv[2]) / (mv[3] - mv[2])), 5) if t >= mv[2] else -1) for mv in sc['moves'])
        if sig != last_sig:
            cl = [static]
            for mv in sc['moves']:
                keys, vec, t0, t1, _, mode = mv
                s = MV.ease((t - t0) / (t1 - t0)) if t >= t0 else 0.0
                if mode == 'in':
                    if t < t0:
                        continue
                    off = np.asarray(vec, float) * (1 - s)
                else:
                    off = np.asarray(vec, float) * s
                cl.append(caster(P, keys, hot=hot, offset=off))
            last_img = MV.shade(cl, cam)
            last_sig = sig
        img = last_img
        if xr and t >= xr['t0']:
            if xr_img is None:
                keys = [k for k in list(sc['static']) + [k for mv in sc['moves'] for k in mv[0]] if k not in xr['ghost']]
                xr_img = 0.72 * MV.shade([caster(P, keys, hot=hot)], cam) + 0.28 * last_img
            a = min(1.0, (t - xr['t0']) / (xr['t1'] - xr['t0']))
            img = (1 - a) * last_img + a * xr_img
        base[:VH, :VW] = MV.finish(img, None)
        yield i, (base * (1 - alpha) + chrgb * alpha).astype(np.uint8)


def render_scene(P, idx, sc):
    os.makedirs(HERE + '/scenes2', exist_ok=True)
    out = HERE + '/scenes2/s%02d.mp4' % idx
    tmp = HERE + '/scenes2/s%02d.part.mp4' % idx
    cmd = ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', '%dx%d' % (FW, FH), '-r', str(FPS), '-i', '-',
           '-c:v', 'libx264', '-crf', '18', '-preset', 'veryfast', '-pix_fmt', 'yuv420p', '-r', str(FPS), tmp]
    pr = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    for i, fr in scene_frames(P, sc):
        pr.stdin.write(fr.tobytes())
    pr.stdin.close()
    if pr.wait() == 0:
        os.replace(tmp, out)
        print('scene', idx, sc['name'], 'done', flush=True)
    else:
        print('scene', idx, sc['name'], 'ffmpeg failed', flush=True)


if __name__ == '__main__':
    mode = sys.argv[1]
    if mode == 'mesh':
        build_extra()
    else:
        P = load_all()
        S = scene_list(P)
        if mode == 'list':
            for i, sc in enumerate(S):
                print(i, sc['name'], sc['dur'])
            print('total', round(sum(sc['dur'] for sc in S), 1), 's')
        elif mode == 'at':
            os.makedirs(HERE + '/stills2', exist_ok=True)
            idx = int(sys.argv[2])
            for i, fr in scene_frames(P, S[idx], only=[float(a) for a in sys.argv[3:]]):
                Image.fromarray(fr).save(HERE + '/stills2/s%02d_f%03d.jpg' % (idx, i), quality=90)
        elif mode == 'scenes':
            for a in sys.argv[2:]:
                render_scene(P, int(a), S[int(a)])
