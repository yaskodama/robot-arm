# カメラ映像を見ながら、立方体と台（箱）を自分で探して載せる
import json, math, os, subprocess, sys, time, urllib.request
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy import ndimage as nd
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot
OUT = sys.argv[1]; DRY = '--dry' in sys.argv
os.makedirs(OUT + '_analysis', exist_ok=True)
ARM = 'http://192.168.3.101'
H, L, L3, LG = .1075, .08285, .07385, .083
W_, H_ = 1920, 1080
FONT = ImageFont.truetype('/System/Library/Fonts/ヒラギノ角ゴシック W6.ttc', 34)
LOG = []; T0 = time.time()
def say(*a):
    s = f'[{time.time()-T0:5.1f}s] ' + ' '.join(str(x) for x in a); print(s, flush=True); LOG.append(s)
# ---------- アーム
def http(path, to=8):
    return urllib.request.urlopen(ARM + path, timeout=to).read().decode()
CUR = [90, 90, 90, 90, 90, 30]
def move(p, ms=None, name=''):
    global CUR
    p = [int(round(v)) for v in p]
    if ms is None: ms = int(max(900, max(abs(a - b) for a, b in zip(p, CUR)) * 32))
    if not DRY:
        http('/arm/pose/' + '/'.join(map(str, p)) + f'/{ms}'); time.sleep(ms / 1000 + .35)
        r = http('/arm/read', 5)
    else: r = 'angles ' + ' '.join(map(str, p))
    if '?' in r and not DRY: time.sleep(.3); r = http('/arm/read', 5)   # 読み戻しが一度だけ欠けることがある
    CUR = p; say(name, p, '→', r.strip())
    return [int(x) if x.lstrip('-').isdigit() else p[i] for i, x in enumerate(r.split()[1:7])] if r.startswith('angles') else None
def ik(r, z, tilt):
    A3 = math.radians(180 - tilt); px = r - LG * math.sin(A3); pz = z - LG * math.cos(A3)
    wx = px - L3 * math.sin(A3); wz = pz - L3 * math.cos(A3) - H; d = math.hypot(wx, wz)
    if d > 2 * L: return None
    half = math.acos(d / (2 * L)); dr = math.atan2(wx, wz); A1 = dr - half; A2 = dr + half
    s = [90 - math.degrees(A1), 90 - math.degrees(A2 - A1), 90 - math.degrees(A3 - A2)]
    return s if all(0 <= v <= 180 for v in s) else None
def ik_best(r, z, pref=0, lo=0, hi=100):
    for k in range(0, 91):
        for t in (pref + k, pref - k):
            if lo <= t <= hi:
                s = ik(r, z, t)
                if s: return s, t
    return None, None
SGN = 1   # 土台の角度の向き（カメラから見て右が正か）。較正で決める
def to_pose(X, Y, z, grip, pref=0):
    """アームの座標（土台の中心が原点、土台 90° の向きが +Y、上が z）→ 関節"""
    r = math.hypot(X, Y); phi = math.degrees(math.atan2(X, Y)) * SGN
    s, t = ik_best(r, z, pref)
    return (None if s is None else [90 + phi, *s, 90, grip]), t
def fk(p, d):
    """関節 → 手先の軸上で手首回転から d の点（アームの座標）"""
    A1 = math.radians(90 - p[1]); A2 = A1 + math.radians(90 - p[2]); A3 = A2 + math.radians(90 - p[3])
    r = L * math.sin(A1) + L * math.sin(A2) + (L3 + d) * math.sin(A3)
    z = H + L * math.cos(A1) + L * math.cos(A2) + (L3 + d) * math.cos(A3)
    phi = math.radians((p[0] - 90) * SGN)
    return np.array([r * math.sin(phi), r * math.cos(phi), z])
# ---------- カメラ（録画しながら、最新のコマを 10 枚/秒で書き出す）
LATEST = OUT + '_analysis/latest.jpg'
ff = subprocess.Popen(['/opt/homebrew/bin/ffmpeg', '-v', 'error', '-y', '-f', 'avfoundation', '-pixel_format', 'nv12', '-framerate', '30', '-video_size', '1920x1080', '-i', '0',
    '-map', '0:v', '-c:v', 'h264_videotoolbox', '-b:v', '8M', OUT + '.mp4',
    '-map', '0:v', '-vf', 'fps=10', '-q:v', '3', '-update', '1', '-atomic_writing', '1', LATEST], stdin=subprocess.PIPE)
def grab(n=2):
    time.sleep(.25); fr = []
    for i in range(n):
        for _ in range(20):
            try: fr.append(np.asarray(Image.open(LATEST).convert('RGB')).astype(np.float32)); break
            except Exception: time.sleep(.05)
        time.sleep(.12)
    return np.mean(fr, 0)
SNAP = [0]
def snap(a, title, marks=(), rects=()):
    im = Image.fromarray(a.clip(0, 255).astype(np.uint8)); d = ImageDraw.Draw(im)
    for (x0, y0, x1, y1, col, lab) in rects: d.rectangle((x0, y0, x1, y1), outline=col, width=6); d.text((x0, y0 - 40), lab, fill=col, font=FONT)
    for (x, y, col, lab) in marks: d.ellipse((x - 22, y - 22, x + 22, y + 22), outline=col, width=6); d.text((x + 26, y - 18), lab, fill=col, font=FONT)
    d.rectangle((0, 0, W_, 60), fill=(0, 0, 0)); d.text((16, 10), f'{time.time()-T0:5.1f} 秒  {title}', fill=(255, 230, 80), font=FONT)
    SNAP[0] += 1; im.resize((960, 540)).save(f'{OUT}_analysis/{SNAP[0]:02d}.jpg', quality=88)
# ---------- 見つける
def find_cube(a, floor_y, exclude=()):
    r, g, b = a[..., 0], a[..., 1], a[..., 2]
    m = (r > 75) & (r < 235) & (r > g * 1.38) & (r > b * 1.55); m[:floor_y] = False
    for (x0, y0, x1, y1) in exclude: m[max(0, int(y0)):int(y1), max(0, int(x0)):int(x1)] = False
    m = nd.binary_closing(m, iterations=5); lab, n = nd.label(m); best = None
    for i, sl in enumerate(nd.find_objects(lab)):
        s = int((lab[sl] == i + 1).sum()); h = sl[0].stop - sl[0].start; w = sl[1].stop - sl[1].start
        if s < 80 or w > 160 or h > 120: continue
        ys, xs = np.where(lab[sl] == i + 1)
        c = (xs.mean() + sl[1].start, ys.mean() + sl[0].start, s, (sl[1].start, sl[0].start, sl[1].stop, sl[0].stop))
        if best is None or s > best[2]: best = c
    return best
def find_box(a, floor_y, exclude=()):
    gray = a.mean(2); sat = a.max(2) - a.min(2)
    ed = nd.uniform_filter(np.abs(nd.sobel(gray, 1)) + np.abs(nd.sobel(gray, 0)), 15)
    m = (ed > 60) | (gray < 120) | (sat > 60); m[:floor_y] = False
    for (x0, y0, x1, y1) in exclude: m[max(0, int(y0)):int(y1), max(0, int(x0)):int(x1)] = False
    m = nd.binary_closing(m, iterations=12); m = nd.binary_fill_holes(m); m = nd.binary_opening(m, iterations=6)
    lab, n = nd.label(m)
    if n == 0: return None
    sz = nd.sum(m, lab, range(1, n + 1)); i = int(np.argmax(sz)); sl = nd.find_objects(lab)[i]
    if sz[i] < 15000: return None
    return (sl[1].start, sl[0].start, sl[1].stop, sl[0].stop)
def blink(p, name):
    """指を開いた画と閉じた画の差 → 指のある所（映像の中の点）"""
    move(p[:5] + [30], name=name + '（指を開く）'); A = grab()
    move(p[:5] + [145], 700, name + '（指を閉じる）'); B = grab()
    m = np.abs(A - B).sum(2) > 60; m = nd.binary_opening(m, iterations=2); m = nd.binary_closing(m, iterations=6)
    lab, n = nd.label(m)
    if n == 0: return None, B
    sz = nd.sum(m, lab, range(1, n + 1)); i = int(np.argmax(sz))
    if sz[i] < 150: return None, B
    ys, xs = np.where(lab == i + 1); y0, y1 = ys.min(), ys.max(); k = ys >= y1 - .3 * (y1 - y0)   # 下の 3 割＝指先
    return (float(xs[k].mean()), float(ys[k].mean()), int(sz[i])), B
# ---------- カメラの模型（ピンホール）
def project(par, Pw):
    R = Rot.from_rotvec(par[:3]).as_matrix(); t = par[3:6]; f = par[6]
    Pc = (R @ np.asarray(Pw).T).T + t; return np.stack([f * Pc[:, 0] / Pc[:, 2] + W_ / 2, f * Pc[:, 1] / Pc[:, 2] + H_ / 2], 1)
def ray_to_plane(par, u, v, h):
    R = Rot.from_rotvec(par[:3]).as_matrix(); t = par[3:6]; f = par[6]
    C = -R.T @ t; dvec = R.T @ np.array([(u - W_ / 2) / f, (v - H_ / 2) / f, 1.0])
    lam = (h - C[2]) / dvec[2]; return C + lam * dvec
def calibrate(samples):
    global SGN
    best = None
    for sgn in (1, -1):
        SGN = sgn
        def res(x):
            P = np.array([fk(p, x[7]) for p, _ in samples]); uv = np.array([q[:2] for _, q in samples])
            return (project(x, P) - uv).ravel()
        for yaw0 in (0, math.pi):
            Rc = Rot.from_euler('xyz', [-math.pi / 2 - .12, 0, yaw0]).inv()   # 前を向いた、少し下向きのカメラ
            C = np.array([0, .5 if yaw0 == 0 else -.5, .1]); rv = Rc.as_rotvec(); t = -Rc.as_matrix() @ C
            x0 = np.r_[rv, t, 1300, .07]
            bnd = ([-7] * 3 + [-3] * 3 + [900, .03], [7] * 3 + [3] * 3 + [2400, .11])
            try:
                s = least_squares(res, x0, bounds=bnd, loss='soft_l1', f_scale=15)
                e = np.hypot(*s.fun.reshape(-1, 2).T); keep = e < max(20, 3 * np.median(e))
                if keep.sum() >= 6 and not keep.all():
                    smp = [x for x, k in zip(samples, keep) if k]
                    def res2(x):
                        P = np.array([fk(p, x[7]) for p, _ in smp]); uv = np.array([q[:2] for _, q in smp]); return (project(x, P) - uv).ravel()
                    s = least_squares(res2, s.x, bounds=bnd, loss='soft_l1', f_scale=15); s.dropped = int((~keep).sum())
            except Exception as e: continue
            rms = math.sqrt(np.mean(s.fun ** 2)); C = -Rot.from_rotvec(s.x[:3]).as_matrix().T @ s.x[3:6]
            if C[2] < 0: continue
            if best is None or rms < best[0]: best = (rms, s.x.copy(), sgn, getattr(s, 'dropped', 0))
    SGN = best[2]; say(f'  外れ値として除いた点：{best[3]}'); return best[:3]
# ================================================================
REST = [90, 90, 90, 90, 90, 30]
try:
    time.sleep(2.0)
    move([90, 80, 50, 50, 90, 30], 2000, 'まっすぐ立つ')
    a = grab(); snap(a, 'はじめの映像')
    # 1) 指の開け閉めで、カメラとアームの対応を取る（立方体や箱にぶつからない高さ 11〜14 cm）
    say('較正：指を開け閉めして、映像の中の指の位置を測る')
    SGN = 1; samples = []
    for (base, r, z) in [(60, .16, .12), (65, .22, .11), (75, .18, .16), (105, .16, .13), (115, .22, .12), (125, .18, .14), (130, .22, .13), (80, .14, .18), (100, .20, .17), (120, .26, .15)]:
        s, t = ik_best(r, z, 30)
        if s is None: continue
        p = [base, *s, 90, 30]; q, B = blink(p, f'較正 土台{base}° {r*100:.0f}cm 高さ{z*100:.0f}cm')
        if q: samples.append((p, q)); snap(B, f'較正 {len(samples)} 点目：指を開け閉めした差から指の位置を測る', marks=[(q[0], q[1], (0, 255, 0), '指')])
        else: say('  指が見つからない（映像の外か、腕の陰）')
    json.dump([[p, q] for p, q in samples], open(OUT + '_analysis/samples.json', 'w'))
    rms, PAR, sg = calibrate(samples); C = -Rot.from_rotvec(PAR[:3]).as_matrix().T @ PAR[3:6]
    say(f'較正の結果：誤差 {rms:.1f} 画素、{len(samples)} 点、カメラの位置 ({C[0]*100:.0f}, {C[1]*100:.0f}, 高さ {C[2]*100:.0f}) cm、焦点 {PAR[6]:.0f} 画素、土台の向き {sg}')
    if rms > 15 or len(samples) < 6: raise SystemExit('較正の誤差が大きいので、中止します')
    move([90, 80, 50, 50, 90, 30], name='まっすぐ立つ（映像を見る）')
    # アームの写る範囲（立方体・箱の探索から外す）
    base_uv = project(PAR, np.array([[0, 0, 0], [0, 0, .3]]))
    ARM_EX = (base_uv[0][0] - 230, 0, base_uv[0][0] + 230, base_uv[0][1] + 40)
    floor_y = int(max(0, project(PAR, np.array([[0, .6, 0]]))[0][1] - 40))
    done = False
    for attempt in range(1, 4):
        a = grab(3)
        cube = find_cube(a, floor_y, [ARM_EX]); 
        if not cube: snap(a, '立方体が見つからない'); raise SystemExit('立方体が見つかりません')
        ex = [ARM_EX, (cube[3][0] - 60, cube[3][1] - 140, cube[3][2] + 60, cube[3][3] + 50)]
        box = find_box(a, floor_y, ex)
        if not box: snap(a, '箱が見つからない'); raise SystemExit('箱が見つかりません')
        # 立方体：ハートは手前の面 → その面の高さ 1.5 cm の平面へ、さらに奥へ 1.5 cm
        P = ray_to_plane(PAR, cube[0], cube[1], .015); Ccam = -Rot.from_rotvec(PAR[:3]).as_matrix().T @ PAR[3:6]
        dh = (P - Ccam); dh[2] = 0; dh /= np.linalg.norm(dh); CUBE = P + dh * .015; CUBE[2] = .015
        # 箱：下の辺の真ん中＝手前の下の角、上の辺＝高さ。奥行き 7 cm の真ん中に置く
        F = ray_to_plane(PAR, (box[0] + box[2]) / 2, box[3], 0.0)
        hs = np.linspace(.02, .15, 131); vs = project(PAR, np.array([F + [0, 0, h] for h in hs]))[:, 1]
        BH = float(np.clip(hs[np.argmin(np.abs(vs - box[1]))], .025, .12))
        dhb = F - Ccam; dhb[2] = 0; dhb /= np.linalg.norm(dhb)
        PLACE = F + dhb * .035; PLACE[2] = BH + .02
        # 届かないときは、箱の中で土台に近い所へ寄せる
        Lb = ray_to_plane(PAR, box[0] + 30, box[3], 0.0); Rb = ray_to_plane(PAR, box[2] - 30, box[3], 0.0)
        cand = [F + dhb * dd + (Rb - Lb) * w for dd in (.035, .025, .045, .02) for w in np.linspace(-.45, .45, 19)]
        cand.sort(key=lambda q: np.linalg.norm((q - PLACE)[:2]))
        for q in cand:
            q = q.copy(); q[2] = BH + .02
            if to_pose(q[0], q[1], q[2], 138, 20)[0] and to_pose(q[0], q[1], q[2] + .06, 138, 30)[0]: PLACE = q; break
        else: raise SystemExit('箱がアームの届く範囲にありません')
        say(f'見つけた（{attempt} 回目）：立方体 ({CUBE[0]*100:.1f}, {CUBE[1]*100:.1f}) cm、土台から {np.hypot(*CUBE[:2])*100:.1f} cm／箱の高さ {BH*100:.1f} cm、置き場所 ({PLACE[0]*100:.1f}, {PLACE[1]*100:.1f}) cm、{np.hypot(*PLACE[:2])*100:.1f} cm')
        pu = project(PAR, np.array([PLACE]))[0]
        snap(a, f'見つけた：立方体は土台から {np.hypot(*CUBE[:2])*100:.0f} cm、箱は高さ {BH*100:.0f} cm', marks=[(cube[0], cube[1], (255, 40, 40), '立方体'), (pu[0], pu[1], (0, 160, 255), '置く所')], rects=[(*box, (0, 160, 255), '箱')])
        # 2) 立方体の真上で指を開け閉めして、ずれを直す
        hov, _ = to_pose(CUBE[0], CUBE[1], .075, 30, 0)
        move([hov[0], 65, 60, 40, 90, 30], name='立方体の方へ向く')
        q, B = blink(hov, '立方体の真上')
        if q:
            pred = project(PAR, np.array([fk(hov, PAR[7])]))[0]
            G = ray_to_plane(PAR, q[0], q[1], fk(hov, PAR[7])[2]); Gp = fk(hov, PAR[7])
            corr = (Gp - G)[:2]
            if np.linalg.norm(corr) < .03: CUBE[:2] += corr
            say(f'  真上で測った指のずれ {np.linalg.norm(corr)*100:.1f} cm → 目標を直す' if np.linalg.norm(corr) < .03 else f'  ずれ {np.linalg.norm(corr)*100:.1f} cm は大きすぎるので使わない')
            snap(B, '立方体の真上：指の位置を映像で確かめる', marks=[(q[0], q[1], (0, 255, 0), '指（実測）'), (pred[0], pred[1], (255, 255, 0), '指（予想）'), (cube[0], cube[1], (255, 40, 40), '立方体')])
        hov, _ = to_pose(CUBE[0], CUBE[1], .075, 30, 0); dn, tl = to_pose(CUBE[0], CUBE[1], .015, 30, 0)
        move(hov, name='立方体の真上（指を開く）'); move(dn, 2200, f'降りる（手先の傾き {tl}°）')
        rb = move(dn[:5] + [145], 1200, 'つかむ'); move(dn[:5] + [138], 400, '少しゆるめる')
        held = rb and 120 <= rb[5] <= 141
        up, _ = to_pose(CUBE[0], CUBE[1], .12, 138, 20); move(up, 2500, '持ち上げる')
        a = grab(); c2 = find_cube(a, floor_y, [ARM_EX])
        still = c2 and abs(c2[0] - cube[0]) < 40 and abs(c2[1] - cube[1]) < 40
        snap(a, f'持ち上げた：指の読み戻し {rb[5] if rb else "?"}（120〜141 ならつかんでいる）' + ('、立方体は元の場所に残っている' if still else ''), marks=[(cube[0], cube[1], (255, 40, 40), '元の場所')])
        if not held or still:
            say('  つかめていない → 指を開いて、もう一度探す'); move(up[:5] + [30], 600, '指を開く'); move([90, 80, 50, 50, 90, 30], name='まっすぐ立つ'); continue
        # 3) 箱へ運んで置く
        pu_, _ = to_pose(PLACE[0], PLACE[1], PLACE[2] + .06, 138, 30); pd_, tl2 = to_pose(PLACE[0], PLACE[1], PLACE[2], 138, 20)
        move([pu_[0], *up[1:]], 3500, '箱の方へ回る'); move(pu_, 2500, '箱の上へ'); move(pd_, 2500, f'箱の上へ降ろす（傾き {tl2}°）')
        move(pd_[:5] + [30], 800, '放す'); move(pu_[:5] + [30], 2000, '上がる')
        move([90, 80, 50, 50, 90, 30], 3000, 'まっすぐに戻る')
        a = grab(3); c3 = find_cube(a, floor_y, [ARM_EX])
        onbox = c3 and box[0] - 20 <= c3[0] <= box[2] + 20 and c3[1] < box[3] - .2 * (box[3] - box[1])
        snap(a, '確かめる：立方体は箱の上にある' if onbox else '確かめる：立方体が箱の上に見えない', marks=[(c3[0], c3[1], (255, 40, 40), '立方体')] if c3 else [], rects=[(*box, (0, 160, 255), '箱')])
        say('結果：' + ('立方体は箱の上にある（映像で確認）' if onbox else '立方体が箱の上に見えない'))
        if onbox: done = True; break
        if c3 and c3[1] > box[3]: say('  床に落ちたので、もう一度'); continue
        break
    say('完了' if done else '未完了')
finally:
    try: move(REST if CUR[5] <= 40 else CUR[:5] + [30], 2500, '終わりの姿勢')
    except Exception as e: say('終わりの姿勢に失敗', e)
    time.sleep(1.5)
    try: ff.stdin.write(b'q'); ff.stdin.flush(); ff.wait(10)
    except Exception: ff.kill()
    json.dump(LOG, open(OUT + '_analysis/log.json', 'w'), ensure_ascii=False, indent=1)
