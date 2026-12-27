# 二つのカメラで、立方体と台（箱）を自分で探して載せる
#  Mac のカメラ：場面全体（立方体・箱のおおよその場所、箱の高さ、結果の確認）
#  手先のカメラ：立方体を真上から見て正確な位置を決める／置いたあとに上から確かめる
import json, math, os, subprocess, sys, time, urllib.request
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy import ndimage as nd
from scipy.optimize import least_squares
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); sys.path.insert(1, '/Users/kodamay/dofbot_pi5')
import wrist, armlib, fitc, locate as LC
LC.load_geo()
OUT = sys.argv[1]; AD = OUT + '_analysis'; os.makedirs(AD, exist_ok=True)
ARM = 'http://192.168.3.101'; W_, H_ = 1920, 1080
FONT = ImageFont.truetype('/System/Library/Fonts/ヒラギノ角ゴシック W6.ttc', 34); FS = ImageFont.truetype('/System/Library/Fonts/ヒラギノ角ゴシック W6.ttc', 22)
LOG = []; T0 = time.time()
def say(*a):
    s = f'[{time.time()-T0:5.1f}s] ' + ' '.join(str(x) for x in a); print(s, flush=True); LOG.append(s)
    try:
        json.dump({'t': round(time.time() - T0, 1), 'log': LOG[-14:], 'step': STEP[0]}, open(AD + '/status.tmp', 'w'), ensure_ascii=False); os.replace(AD + '/status.tmp', AD + '/status.json')
    except Exception: pass
STEP = ['準備']
def stage(name): STEP[0] = name; say('■ ' + name)
def http(path, to=8):
    """板の HTTP はときどき数十秒止まる（実測 40 秒）→ 1 分まで待って送り直す"""
    t_end = time.time() + 60
    while True:
        try: return urllib.request.urlopen(ARM + path, timeout=to).read().decode()
        except Exception as e:
            if time.time() > t_end: raise
            say('  板が応答しない → 待って送り直す'); time.sleep(5)
CUR = [90, 90, 90, 90, 90, 30]
def move(p, ms=None, name=''):
    global CUR
    p = [int(round(v)) for v in p]
    if ms is None: ms = int(max(2000, max(abs(a - b) for a, b in zip(p, CUR)) * 50))   # 速い動きの直後に基板が止まった（4回）→ 成功した回と同じ 2 秒以上に
    http('/arm/pose/' + '/'.join(map(str, p)) + f'/{ms}'); time.sleep(ms / 1000 + .35)
    r = http('/arm/read', 5)
    if '?' in r: time.sleep(.3); r = http('/arm/read', 5)
    if '?' in r and 'no answer' in r: CUR = p; say(name, p, '→', r.strip()); raise SystemExit('アームの基板（サーボ）が応答しない → 中止')
    CUR = p; say(name, p, '→', r.strip())
    return [int(x) if x.lstrip('-').isdigit() else p[i] for i, x in enumerate(r.split()[1:7])] if r.startswith('angles') else None
# 座標：locate.py と同じ（x＝土台 90° の向き、z＝横、y＝上）。土台の角度 s1 = 90 + atan2(-z, x)
def s1_of(x, z): return 90 + math.degrees(math.atan2(-z, x))
def lc_to_w(x, z, h=0.0): return np.array([z, x, h])          # fitc の座標（X 横, Y 前, Z 上）へ
def w_to_lc(P): return P[1], P[0]
# ---------- Mac のカメラ
LATEST = AD + '/latest.jpg'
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
def snap(a, title, marks=(), rects=(), inset=None, inset_marks=(), inset_title=''):
    im = Image.fromarray(a.clip(0, 255).astype(np.uint8)); d = ImageDraw.Draw(im)
    for (x0, y0, x1, y1, col, lab) in rects: d.rectangle((x0, y0, x1, y1), outline=col, width=6); d.text((x0, y0 - 40), lab, fill=col, font=FONT)
    for (x, y, col, lab) in marks: d.ellipse((x - 22, y - 22, x + 22, y + 22), outline=col, width=6); d.text((x + 26, y - 18), lab, fill=col, font=FONT)
    if inset is not None:
        wi = Image.fromarray(inset.clip(0, 255).astype(np.uint8)).resize((480, 360), Image.NEAREST); dw = ImageDraw.Draw(wi)
        for (x, y, col, lab) in inset_marks: x, y = x * 3, y * 3; dw.ellipse((x - 14, y - 14, x + 14, y + 14), outline=col, width=4); dw.text((x + 16, y - 12), lab, fill=col, font=FS)
        dw.rectangle((0, 0, 480, 30), fill=(0, 0, 0)); dw.text((8, 3), '手先のカメラ ' + inset_title, fill=(120, 255, 160), font=FS)
        im.paste(wi, (W_ - 500, 80)); d.rectangle((W_ - 502, 78, W_ - 18, 442), outline=(120, 255, 160), width=4)
    d.rectangle((0, 0, W_, 60), fill=(0, 0, 0)); d.text((16, 10), f'{time.time()-T0:5.1f} 秒  {title}', fill=(255, 230, 80), font=FONT)
    SNAP[0] += 1; im.resize((960, 540)).save(f'{AD}/{SNAP[0]:02d}.jpg', quality=88)
    im.resize((960, 540)).save(AD + '/snap.tmp.jpg', quality=85); os.replace(AD + '/snap.tmp.jpg', AD + '/snap.jpg')
def find_hearts(a, floor_y, exclude=()):
    r, g, b = a[..., 0], a[..., 1], a[..., 2]
    m = (r > 75) & (r < 235) & (r > g * 1.38) & (r > b * 1.55); m[:floor_y] = False
    for (x0, y0, x1, y1) in exclude: m[max(0, int(y0)):int(y1), max(0, int(x0)):int(x1)] = False
    m = nd.binary_closing(m, iterations=5); lab, n = nd.label(m); best = None
    for i, sl in enumerate(nd.find_objects(lab)):
        s = int((lab[sl] == i + 1).sum()); h = sl[0].stop - sl[0].start; w = sl[1].stop - sl[1].start
        if s < 60 or w > 160 or h > 120: continue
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
    move(p[:5] + [30], name=name + '（指を開く）'); A = grab()
    move(p[:5] + [145], 1200, name + '（指を閉じる）'); B = grab()
    move(p[:5] + [30], 1200, name + '（指を開く・2）'); A2 = grab()
    # 指は 開→閉 と 閉→開 の両方で変わり、開どうしでは変わらない。背景の人の動きは開どうしでも変わる
    m = (np.abs(A - B).sum(2) > 60) & (np.abs(A2 - B).sum(2) > 60) & ~(nd.binary_dilation(np.abs(A - A2).sum(2) > 45, iterations=6)); m = nd.binary_opening(m, iterations=2); m = nd.binary_closing(m, iterations=6)
    lab, n = nd.label(m)
    if n == 0: return None, B
    sz = nd.sum(m, lab, range(1, n + 1)); i = int(np.argmax(sz))
    if sz[i] < 150 or sz[i] > 200000: return None, B
    ys, xs = np.where(lab == i + 1); y0, y1 = ys.min(), ys.max(); k = ys >= y1 - .3 * (y1 - y0)
    return (float(xs[k].mean()), float(ys[k].mean())), B
# ---------- 手先のカメラ
def wshot(): 
    img = wrist.shot()
    if img is None: time.sleep(1); img = wrist.shot()
    if img is not None:
        Image.fromarray(img.astype(np.uint8)).resize((480, 360), Image.NEAREST).save(AD + '/wrist.tmp.jpg', quality=90); os.replace(AD + '/wrist.tmp.jpg', AD + '/wrist.jpg')
    return img
F_W = 80 / math.tan(math.radians(30))
def wlook(x, z, name):
    """立方体があるはずの所を真上から見る → (画像, 見つけた点, 机の上の位置)"""
    r = math.hypot(x, z); look, a3, dist = LC.look_pose(max(r, .141))
    if look is None: return None, None, None, None
    s1 = round(s1_of(x, z)); move([s1, *look, 90, 30], name=name)
    img = wshot(); c = wrist.find_cube(img) if img is not None else None
    if not c: return img, None, None, (s1, look)
    wx, wz = LC.world_of(c[0], c[1], s1, look, 160, 120); return img, c, (wx, wz), (s1, look)
# ================================================================
REST_UP = [90, 80, 50, 50, 90, 30]
LEARN = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'learn.json')
try: LRN = json.load(open(LEARN))
except Exception: LRN = {}
def save_learn():
    json.dump(LRN, open(LEARN, 'w'), ensure_ascii=False, indent=1)
try:
    say('手先のカメラ：', wrist.cam_on())
    time.sleep(1.5); move(REST_UP, 2000, 'まっすぐ立つ')
    a0 = grab(3); snap(a0, 'はじめの映像（Mac のカメラ）')
    samples = []
    if 'mac_par' in LRN: PAR = np.array(LRN['mac_par']); rms = LRN.get('mac_rms', 99); say(f'Mac のカメラ：前回の較正を見当に使う（誤差 {rms:.0f} 画素。カメラが動いていれば当てにならない）')
    else: PAR = np.array([0, .5, .12, 0, -.1, 0, 1500.0]); rms = 999; say('Mac のカメラ：較正なし（立方体をつかんでから、つかんだ立方体を目印に較正する）')
    base_uv = fitc.proj(PAR, np.array([[0, 0, 0]]))[0]
    ARM_EX = (base_uv[0] - 260, 0, base_uv[0] + 260, base_uv[1] + 5)
    floor_y = 360   # 床（紙）が写る範囲の上の端（較正の誤差に左右されないよう固定）
    done = False
    for attempt in range(1, 4):
        a = grab(3); hc = find_hearts(a, floor_y)
        if hc:
            P = fitc.ray_plane(PAR, hc[0], hc[1], .015); gx, gz = w_to_lc(P)
            say(f'Mac の映像：立方体はおよそ 土台{s1_of(gx, gz):.0f}°、{math.hypot(gx, gz)*100:.0f} cm')
        else:
            gx, gz = .16, 0.0; say('Mac の映像では立方体が見えない（アームの陰）→ 手先のカメラで正面から探す')
        snap(a, '立方体を探す（Mac のカメラ）', marks=[(hc[0], hc[1], (255, 40, 40), '立方体？')] if hc else [])
        stage('2. 手先のカメラで立方体を探し、真上から位置を詰める')
        rg = math.hypot(gx, gz)
        sweep = [(r_ * math.cos(math.radians(b_)), -r_ * math.sin(math.radians(b_))) for r_ in (.15, .20) for b_ in (0, -15, 15, -30, 30, -45, 45)]
        start = None
        if hc and rms < 40 and .12 <= rg <= .24: start = (gx, gz); say('  Mac の映像の見当から探す')
        elif 'cube_last' in LRN: start = tuple(LRN['cube_last']); say(f'  前回見つけた場所（土台 {s1_of(*start):.0f}°、{math.hypot(*start)*100:.0f} cm）から近い順に探す')
        if start: sweep.sort(key=lambda q: math.hypot(q[0] - start[0], q[1] - start[1])); tries = [start] + sweep
        else: tries = sweep
        if False: tries = [(gx, gz)] + [(math.hypot(gx, gz) * math.cos(math.radians(s1_of(gx, gz) - 90 + d)), -math.hypot(gx, gz) * math.sin(math.radians(s1_of(gx, gz) - 90 + d))) for d in (-12, 12, -24, 24)]
        found = None
        for (tx, tz) in tries:
            img, c, w, sl = wlook(tx, tz, '手先のカメラで探す')
            if c: found = w; snap(grab(), '手先のカメラで立方体を見つけた', inset=img, inset_marks=[(c[0], c[1], (255, 60, 60), '立方体')], inset_title='見つけた'); break
        if not found: say('手先のカメラでも見つからない'); break
        x, z = found; confirmed = False
        for k in range(6):
            img, c, w, sl = wlook(x, z, f'真上から位置を詰める {k+1}')
            if not c: say('  見失った → 探し直す'); break
            mv = math.hypot(w[0] - x, w[1] - z); x, z = x + .45 * (w[0] - x), z + .45 * (w[1] - z)   # 全部動かすと行き過ぎて左右に振れた（実測）
            snap(grab(), f'真上から位置を詰める {k+1}：ずれ {mv*100:.1f} cm', inset=img, inset_marks=[(c[0], c[1], (255, 60, 60), '立方体'), (80, 60, (255, 255, 0), '中心')], inset_title=f'ずれ {mv*100:.1f} cm')
            if mv < .008:
                # 確認：もう一枚撮って、同じ所に立方体が見えたらつかむ
                img2, c2, w2, _ = wlook(x, z, '確認（もう一枚）')
                if c2 and math.hypot(w2[0] - x, w2[1] - z) < .012:
                    confirmed = True; snap(grab(), '確認できた：手先のカメラで立方体が真下にある → つかむ', inset=img2, inset_marks=[(c2[0], c2[1], (255, 60, 60), '立方体')], inset_title='確認できた'); break
        if not confirmed: say('  手先のカメラで立方体を確認できない → つかまずに探し直す'); continue
        LRN['cube_last'] = [x, z]; save_learn()
        r = math.hypot(x, z); s1 = round(s1_of(x, z)); pre, grasp, a3 = LC.grasp_poses(r)
        say(f'立方体の位置（手先のカメラで確認）：土台 {s1}°、{r*100:.1f} cm')
        if not grasp:
            g_, tg = armlib.ik_best(r, .015, 0); p_, tp = armlib.ik_best(r, .07, 0)
            if g_ and p_: grasp, pre = g_, p_; say(f'  近いので、手先を真下に向けてつかむ（傾き {tg}°）')
            else: say('この位置はつかめない'); break
        stage('3. 立方体をつかむ')
        move([s1, *pre, 90, 30], 2000, 'つかむ前の姿勢'); move([s1, *grasp, 90, 30], 1800, '降りる')
        rb = move([s1, *grasp, 90, 145], 1200, 'つかむ'); move([s1, *grasp, 90, 138], 400, '少しゆるめる')
        held = rb and 120 <= rb[5] <= 141
        if not held:
            say(f'  指の読み戻し {rb[5] if rb else "?"}＝空振り → 持ち上げずに指を開き、手先のカメラで見直す')
            move([s1, *grasp, 90, 30], 800, '指を開く'); move([s1, *pre, 90, 30], 2000, '上がる'); continue
        upS, _ = armlib.ik_best(r, .12, 30); up = [s1, *upS, 90, 138]; move(up, 2500, '持ち上げる')
        a = grab(2); hc2 = find_hearts(a, floor_y)
        snap(a, f'持ち上げた：指の読み戻し {rb[5] if rb else "?"}（120〜141 ならつかんでいる）', marks=[(hc2[0], hc2[1], (255, 40, 40), '立方体')] if hc2 else [])
        if not held:
            say('  つかめていない → 指を開いて、もう一度探す'); move(up[:5] + [30], 600, '指を開く'); move(REST_UP, name='まっすぐ立つ'); continue
        stage('4a. つかんだ立方体を目印にして、Mac のカメラを較正する')
        held_pts = []
        for (db, rr_, zz) in [(0, .16, .12), (-20, .18, .10), (20, .18, .14), (35, .20, .12), (-35, .16, .15), (10, .22, .11)]:
            sh_, _ = armlib.ik_best(rr_, zz, 30)
            if sh_ is None: continue
            pp = [max(20, min(160, s1 + db)), *sh_, 90, 138]; move(pp, None, f'目印として見せる（土台 {pp[0]}°）')
            ah = grab(2); hh = find_hearts(ah, 0)
            if hh: held_pts.append((pp, hh[:2])); snap(ah, f'つかんだ立方体を目印に較正 {len(held_pts)} 点目', marks=[(hh[0], hh[1], (255, 40, 40), '立方体（つかんでいる）')])
        samples = held_pts
        extra = []
        if hc: extra += [(lc_to_w(x, z, .015), hc[:2])] * 3
        if hc2:
            Pg = fitc.fk(up, LC.LG)
            PAR = PAR if len(samples) < 4 else fitc.fit_robust(samples)[1]
            if np.linalg.norm(fitc.proj(PAR, np.array([Pg]))[0] - hc2[:2]) < 120: extra += [(Pg, hc2[:2])] * 2
        if len(samples) + len(extra) >= 5:
            rms2, PAR, _, _ = fitc.fit_robust(samples, extra=extra); say(f'Mac のカメラの較正：{len(samples)} 点＋床の立方体 → 誤差 {rms2:.0f} 画素'); LRN['mac_par'] = [float(v) for v in PAR]; LRN['mac_rms'] = float(rms2); save_learn()
        else: say('  目印が足りず、較正できない')
        stage('4. Mac のカメラで箱（台）の位置と高さを測る')
        move([90, *up[1:]], 2500, '映像を見るために正面へ'); a = grab(3)
        box = find_box(a, floor_y, [ARM_EX])
        if not box:
            snap(a, '箱が見つからない'); say('箱が見つからない → 立方体を元の場所に戻す')
            move([s1, *pre, 90, 138], 2500, '元の場所の上へ'); move([s1, *grasp, 90, 138], 1800, '降ろす'); move([s1, *grasp, 90, 30], 800, '放す'); move([s1, *pre, 90, 30], 1500, '上がる'); break
        Ccam = PAR[:3]; Fp = fitc.ray_plane(PAR, (box[0] + box[2]) / 2, box[3], 0.0)
        hs = np.linspace(.02, .15, 131); vs = fitc.proj(PAR, np.array([Fp + [0, 0, h] for h in hs]))[:, 1]
        BH = float(np.clip(hs[np.argmin(np.abs(vs - box[1]))], .025, .12))
        dv = Fp - Ccam; dv[2] = 0; dv /= np.linalg.norm(dv)
        cand = []
        for dd in (.04, .03, .05, .025):
            for wv in np.linspace(-.4, .4, 17):
                Lb = fitc.ray_plane(PAR, box[0] + 30, box[3], 0.0); Rb = fitc.ray_plane(PAR, box[2] - 30, box[3], 0.0)
                q = Fp + dv * dd + (Rb - Lb) * wv; cand.append(q)
        cand.sort(key=lambda q: np.linalg.norm((q - (Fp + dv * .04))[:2]))
        PL = None
        for q in cand:
            px_, pz_ = w_to_lc(q); rr = math.hypot(px_, pz_)
            sd, td = armlib.ik_best(rr, BH + .03, 20); su, tu = armlib.ik_best(rr, BH + .09, 30)
            if sd and su: PL = (px_, pz_, rr, sd, su); break
        if not PL: say('箱がアームの届く範囲にない'); break
        px_, pz_, rr, sd, su = PL; s1b = round(s1_of(px_, pz_))
        pu = fitc.proj(PAR, np.array([lc_to_w(px_, pz_, BH)]))[0]
        say(f'箱（Mac のカメラ）：高さ {BH*100:.1f} cm、置く所は 土台 {s1b}°、{rr*100:.1f} cm')
        snap(a, f'箱を見つけた：高さ {BH*100:.0f} cm、置く所は土台 {s1b}°・{rr*100:.0f} cm', rects=[(*box, (0, 160, 255), '箱')], marks=[(pu[0], pu[1], (0, 160, 255), '置く所')])
        stage('5. 箱の上へ運んで置く')
        move([s1b, *up[1:]], 3500, '箱の方へ回る'); move([s1b, *su, 90, 138], 2500, '箱の上へ')
        move([s1b, *sd, 90, 138], 2500, '箱の上へ降ろす'); move([s1b, *sd, 90, 30], 800, '放す'); move([s1b, *su, 90, 30], 2000, '上がる')
        stage('6. 二台のカメラで、箱の上に載ったかを確かめる')
        look, a3l, dist = LC.look_pose(max(rr, .141)); onbox_w = None; img = None; c = None
        if look:
            move([s1b, *look, 90, 30], 1800, '上から確かめる'); img = wshot(); c = wrist.find_cube(img) if img is not None else None
            if c:
                wpx = max(c[3][2] - c[3][0], c[3][3] - c[3][1]); D = F_W * .030 / max(wpx, 1)
                cam_h = wrist.cam_frame(s1b, look)[0][1]; top = cam_h - D * .9
                onbox_w = top > .03 + BH * .5; say(f'  手先のカメラ：立方体の上面までの距離 {D*100:.1f} cm → 上面の高さ およそ {top*100:.1f} cm（床なら 3 cm、箱の上なら {BH*100+3:.0f} cm）')
        move(REST_UP, 3000, 'まっすぐに戻る'); a = grab(3); hc3 = find_hearts(a, floor_y)
        onbox_m = bool(hc3) and box[0] - 30 <= hc3[0] <= box[2] + 30 and hc3[1] < box[3] - .15 * (box[3] - box[1])
        ok = onbox_m or (onbox_w and not (hc3 and hc3[1] > box[3]))
        snap(a, ('確かめる：立方体は箱の上にある' if ok else '確かめる：立方体が箱の上に見えない') + f'（Mac {"○" if onbox_m else "×"}・手先 {"○" if onbox_w else ("×" if onbox_w is not None else "－")}）',
             marks=[(hc3[0], hc3[1], (255, 40, 40), '立方体')] if hc3 else [], rects=[(*box, (0, 160, 255), '箱')],
             inset=img, inset_marks=[(c[0], c[1], (255, 60, 60), '立方体')] if c else [], inset_title='置いたあと')
        say('結果：' + ('立方体は箱の上にある（映像で確認）' if ok else '箱の上に見えない'))
        if ok: done = True; break
        if hc3 and hc3[1] > box[3]: say('  床に落ちたので、もう一度'); continue
        break
    stage('完了：立方体は箱の上' if done else '未完了'); say('完了' if done else '未完了')
finally:
    try: move(REST_UP if CUR[5] <= 40 else CUR[:5] + [30], 2500, '終わりの姿勢')
    except Exception as e: say('終わりの姿勢に失敗', e)
    time.sleep(1.5)
    try: ff.stdin.write(b'q'); ff.stdin.flush(); ff.wait(10)
    except Exception: ff.kill()
    json.dump(LOG, open(AD + '/log.json', 'w'), ensure_ascii=False, indent=1)
