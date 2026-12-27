# v6：立方体 2 個（青・緑）を順に台（青い本）へ載せる（v5 を 2 個に拡張）。動きは live.json に書き出してリアルタイム CG に映し、
#     失敗しそうなときは LLM（Claude）に数値と記録だけを送って助言をもらう（映像は外に出さない）。
#  Mac のカメラ：場面全体（立方体・箱のおおよその場所、箱の高さ、結果の確認）
#  手先のカメラ：立方体を真上から見て正確な位置を決める／置いたあとに上から確かめる
import json, math, os, subprocess, sys, time, urllib.request
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy import ndimage as nd
from scipy.optimize import least_squares
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); sys.path.insert(1, '/Users/kodamay/dofbot_pi5')
import wrist, armlib, fitc, stereo, locate as LC
LC.load_geo()
OUT = sys.argv[1]; AD = OUT + '_analysis'; os.makedirs(AD, exist_ok=True)
# 二つ同時に動かさない（前の回が後始末で残り、指令がぶつかった）
LOCK = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'run.lock')
try:
    old = int(open(LOCK).read()); os.kill(old, 0); print('別の回が動いている（pid', old, '）→ 中止'); sys.exit(1)
except (FileNotFoundError, ValueError, ProcessLookupError): pass
open(LOCK, 'w').write(str(os.getpid()))
GIVEUP = [False]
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
            if time.time() > t_end or GIVEUP[0]: raise
            say('  板が応答しない → 待って送り直す'); time.sleep(5)
CUR = [90, 90, 90, 90, 90, 30]
HOLD = [False]; CUBEP = [None]; BOXP = [None]; ADV = ['']; POSES = []; SEQ = [0]
CST = {'blue': {'pos': None, 'held': False}, 'green': {'pos': None, 'held': False}}
def live(frm, to, ms):
    SEQ[0] += 1
    rec = {'seq': SEQ[0], 't': round(time.time() - FF_T0, 2), 'from': list(frm), 'to': list(to), 'ms': ms, 'holding': HOLD[0], 'cube': CUBEP[0], 'cubes': {k: dict(v) for k, v in CST.items()}, 'cur': COL[0], 'box': BOXP[0], 'step': STEP[0], 'advice': ADV[0]}
    POSES.append(rec)
    try: json.dump(rec, open(AD + '/live.tmp', 'w'), ensure_ascii=False); os.replace(AD + '/live.tmp', AD + '/live.json')
    except Exception: pass
def move(p, ms=None, name=''):
    global CUR
    p = [int(round(v)) for v in p]
    if ms is None: ms = int(max(2000, max(abs(a - b) for a, b in zip(p, CUR)) * 50))   # 速い動きの直後に基板が止まった（4回）→ 成功した回と同じ 2 秒以上に
    live(CUR, p, ms)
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
ff = subprocess.Popen(['/opt/homebrew/bin/ffmpeg', '-v', 'error', '-y', '-f', 'avfoundation', '-pixel_format', 'nv12', '-framerate', '30', '-video_size', '1920x1080', '-i', os.environ.get('SCENE_CAM', 'j5create 360 Meeting Webcam'),
    '-map', '0:v', '-c:v', 'h264_videotoolbox', '-b:v', '8M', OUT + '.mp4',
    '-map', '0:v', '-vf', 'fps=10', '-q:v', '3', '-update', '1', '-atomic_writing', '1', LATEST], stdin=subprocess.PIPE)
FF_T0 = time.time() + 1.0   # 録画の 0 秒（カメラの立ち上がりにおよそ 1 秒）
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
    m = (r > 115) & (r < 235) & (r > g * 1.3) & (b > g * .95) & (r > b * 1.12); m[:floor_y] = False   # ハートは桃色がかった赤（b>g）。箱の印刷・基板は茶色がかる（b<g）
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
WSEQ = [0]
def wshot(): 
    img = wrist.shot()
    if img is None: time.sleep(1); img = wrist.shot()
    if img is not None:
        Image.fromarray(img.astype(np.uint8)).resize((480, 360), Image.NEAREST).save(AD + '/wrist.tmp.jpg', quality=90); os.replace(AD + '/wrist.tmp.jpg', AD + '/wrist.jpg')
        os.makedirs(AD + '/wrist_seq', exist_ok=True); WSEQ[0] += 1; Image.fromarray(img.astype(np.uint8)).resize((480, 360), Image.NEAREST).save(f'{AD}/wrist_seq/{WSEQ[0]:04d}_{time.time() - FF_T0:07.2f}.jpg', quality=90)   # 動画用：手首のカメラの全コマ（録画の 0 秒からの時刻つき）
    return img
F_W = 80 / math.tan(math.radians(30))
COL = ['blue']
def find_col(img, col=None):
    """上から見た立方体の上面の色（青：濃い青／緑：濃い緑）で探す。近くから見ると画面の半分ほどに写る（12/26 実測）"""
    col = col or COL[0]; a = img.astype(float); r, g, b = a[..., 0], a[..., 1], a[..., 2]
    # 12/27 1:08 暗い部屋で上面の青が (9,33,47) と写り、b>60 では見落とした → 基準をゆるめた
    m = ((b > r + 25) & (b >= g + 8) & (b > 32)) if col == 'blue' else ((g > r + 8) & (g > b + 3) & (g > 30) & (a.mean(2) < 110))
    m[:3] = False; m = nd.binary_opening(m, iterations=2); lab, n = nd.label(m); best = None
    for i, sl in enumerate(nd.find_objects(lab)):
        sz = int((lab[sl] == i + 1).sum()); h = sl[0].stop - sl[0].start; w = sl[1].stop - sl[1].start
        if sz < 150 or sz > 11000 or sz / float(w * h) < .45: continue
        ys, xs = np.where(lab[sl] == i + 1); c = (float(xs.mean() + sl[1].start), float(ys.mean() + sl[0].start), sz, (sl[1].start, sl[0].start, sl[1].stop, sl[0].stop))
        if best is None or sz > best[2]: best = c
    return best
def wlook(x, z, name):
    """立方体があるはずの所を真上から見る → (画像, 見つけた点, 机の上の位置)"""
    r = math.hypot(x, z); look, a3, dist = LC.look_pose(max(r, .141))
    if look is None: return None, None, None, None
    s1 = round(s1_of(x, z)); move([s1, *look, 90, 30], name=name)
    img = wshot(); c = find_col(img) if img is not None else None
    if not c: return img, None, None, (s1, look)
    wx, wz = LC.world_of(c[0], c[1], s1, look, 160, 120); return img, c, (wx, wz), (s1, look)
# ---------- LLM（Claude）の助言：数値と記録の文字だけを送る（映像・画像は送らない）
ADJ = {'cube_dx': 0.0, 'cube_dz': 0.0, 'grasp_dy': 0.0, 'place_dr': 0.0, 'place_db': 0.0}
def advise(event, ctx):
    key = os.environ.get('ANTHROPIC_API_KEY')
    acts = {'grasp_miss': 'shift（つかむ位置をずらす dx_cm, dz_cm：x=アームの正面方向, z=横）／lower（もっと低くつかむ dy_cm は -2〜0）／research（探し直す）',
            'not_confirmed': 'research（探し直す）／shift（探す位置をずらす dx_cm, dz_cm）',
            'place_fail': 'place_shift（置く場所を土台からの距離 dr_cm・角度 db_deg だけずらす）／research（落ちた立方体を探し直す）',
            'box_missing': 'box_research（台を広く探し直す）'}
    prompt = (f"あなたは床の上の5関節＋指のロボットアーム（DOFBOT）の動作を見守る助言者です。立方体2個（一辺3cm、上の面が青と緑）を順につかみ、青い本（高さ2.4cm）の上に並べて置く作業中です。いま扱っているのは{'青' if COL[0]=='blue' else '緑'}の立方体です。注意：「台の上ではない」という判定は誤ることがあります（前回、台の角に載った立方体を、まわりの青が27%しかないため「台の上ではない」と判定した）。手先のカメラで立方体が見えていて、指の読み戻しで放したことが分かっているなら、落ちたと決めつけず、判定の誤りの可能性も考えてください。次のことが起きました。\n"
              f"出来事: {event}\n状況（数値）: {json.dumps(ctx, ensure_ascii=False)}\nこれまでの調整: {json.dumps(ADJ)}\n最近の記録:\n" + '\n'.join(LOG[-25:]) +
              f"\n\n選べる対処: {acts.get(event, 'research')}\n"
              "JSON だけで答えてください。形式: {\"action\": \"...\", \"dx_cm\": 0, \"dz_cm\": 0, \"dy_cm\": 0, \"dr_cm\": 0, \"db_deg\": 0, \"reason\": \"日本語で一文\"}。ずらす量は小さく（2cm・5°以内）。")
    out = None
    if key:
        try:
            req = urllib.request.Request('https://api.anthropic.com/v1/messages', data=json.dumps({'model': 'claude-sonnet-5-5', 'max_tokens': 1500, 'messages': [{'role': 'user', 'content': prompt}]}).encode(),
                headers={'x-api-key': key, 'anthropic-version': '2023-06-01', 'content-type': 'application/json'})
            txt = ''.join(b.get('text', '') for b in json.loads(urllib.request.urlopen(req, timeout=40).read())['content'] if b.get('type') == 'text')   # 考えの段落が先に来ることがある
            out = json.loads(txt[txt.index('{'):txt.rindex('}') + 1])
        except Exception as e: say('  LLM に聞けなかった：', type(e).__name__)
    if not out: out = {'action': 'research', 'reason': '（LLM の答えがないので、探し直す）'}
    cl = lambda v, m: max(-m, min(m, float(v or 0)))
    a = out.get('action', 'research')
    if a == 'shift': ADJ['cube_dx'] += cl(out.get('dx_cm'), 2) / 100; ADJ['cube_dz'] += cl(out.get('dz_cm'), 2) / 100
    if a == 'lower': ADJ['grasp_dy'] = max(-.02, ADJ['grasp_dy'] + cl(out.get('dy_cm'), 2) / 100)
    if a == 'place_shift': ADJ['place_dr'] += cl(out.get('dr_cm'), 2) / 100; ADJ['place_db'] += cl(out.get('db_deg'), 5)
    ADV[0] = f"{out.get('reason', '')}（対処：{a}）"; say('LLM の助言：', ADV[0])
    LOGADV.append({'t': round(time.time() - T0, 1), 'event': event, 'ctx': ctx, 'answer': out}); return a
LOGADV = []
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
    floor_y = 250   # 床（紙）が写る範囲の上の端
    stage('1. 台（青い本）を手先のカメラで探す')
    FLOOR_MEAS = .04          # 床を測ると 4 cm と出る（実測、カメラの模型のずれ）。これより 3 cm 以上高ければ箱
    BOX_H = LRN.get('box_h', .044)   # 箱の高さ：前回うまく置けたときの値（12/26 02:12 の成功）
    def probe(b, r):
        sA = stereo.look_at(r, .14); sB = None
        for d in (.22, .20, .18, .16):
            sB = stereo.look_at(r, d)
            if sB: break
        if not sA or not sB: return None
        sA = [round(v) for v in sA]; sB = [round(v) for v in sB]
        move([b, *sA, 90, 30], name=f'箱を探す 土台{b}° {r*100:.0f}cm（近くから）'); A = wshot()
        move([b, *sB, 90, 30], name='（遠くから）'); B = wshot()
        h, ncc, sd = stereo.height(A, sA, B, sB, b)
        up_ = None   # あとで、同じ回の床との差で決める
        say(f'  面の高さ（測定値）{h if h is None else round(h*100,1)} cm、一致度 {ncc:.2f}、模様 {sd:.0f}')
        snap(grab(), f'箱を探す：土台 {b}°・{r*100:.0f} cm の面の高さ（測定値）{(h or 0)*100:.1f} cm', inset=A, inset_title=f'高さ {(h or 0)*100:.1f} cm・一致度 {ncc:.2f}')
        return (b, r, h, ncc, up_)
    # 手先のカメラで青い本を探す（手本の CG の位置＝土台 145°・26 cm から近い順）
    def blue(img):
        r_, g_, b_ = img[..., 0].astype(float), img[..., 1].astype(float), img[..., 2].astype(float)
        m = (b_ > r_ + 35) & (b_ >= g_ - 10) & (b_ > 60); m[:6] = False
        f = float(m.mean()); ys, xs = np.nonzero(m)
        return f, (float(xs.mean()), float(ys.mean())) if len(xs) > 30 else None
    RESET = False   # 片付け：台の上の立方体を床の最初の場所へ戻す
    prior = LRN.get('book_last', [145, .24])   # この回の前に見つけた台の場所（12/26 14:31 に 143°・24.2 cm）から
    grid = sorted([(round(prior[0]), round(prior[1], 2))] + [(b_, r_) for r_ in (.22, .19, .16, .25, .28) for b_ in (165, 157, 173, 149, 180, 141, 133, 125)], key=lambda q: abs(q[0] - prior[0]) / 7 + abs(q[1] - prior[1]) * 25)
    hits = [] if not RESET else [(1, LRN['book_last'][1] * math.cos(math.radians(LRN['book_last'][0] - 90)), -LRN['book_last'][1] * math.sin(math.radians(LRN['book_last'][0] - 90)))]
    for (b, r) in ([] if RESET else grid):
        look = stereo.look_at(r, .16) or stereo.look_at(r, .14)
        if not look: continue
        look = [round(v) for v in look]; move([b, *look, 90, 30], name=f'台を探す 土台{b}° {r*100:.0f}cm')
        img = wshot()
        if img is None: continue
        f, cen = blue(img); say(f'  青い部分 {f*100:.0f}%')
        snap(grab(), f'台を探す：土台 {b}°・{r*100:.0f} cm は青 {f*100:.0f}%', inset=img, inset_title=f'青 {f*100:.0f}%')
        if f > .25 and cen:
            wx, wz = LC.world_of(cen[0], cen[1], b, look, 160, 120); hits.append((f, wx, wz))
            if f > .6 or len(hits) >= 2: break
    if not hits: say('台（青い本）が見つからない'); advise('box_missing', {'searched': grid}); raise SystemExit('台が見つかりません')
    hits.sort(reverse=True); wx = sum(h[1] for h in hits[:2]) / len(hits[:2]); wz = sum(h[2] for h in hits[:2]) / len(hits[:2])
    BOX_B = round(s1_of(wx, wz)); BOX_R = math.hypot(wx, wz); BOX_H = .024
    BOXP[0] = [BOX_B, BOX_R, BOX_H]; LRN['book_last'] = [BOX_B, BOX_R]; save_learn()
    snap(grab(), f'台の場所：土台 {BOX_B}°・{BOX_R*100:.0f} cm（手先のカメラで青い本の中心）')
    say(f'台の場所：土台 {BOX_B}°、{BOX_R*100:.1f} cm（手先のカメラで確認）、高さ {BOX_H*100:.1f} cm')
    move(REST_UP, name='まっすぐ立つ')
    # 置く順番と場所：手本と同じく青を先に台の奥へ、緑をその手前（アーム寄り）に。2 個は土台からの距離で 4 cm 離す
    # 指は土台の向きと直角に開くので、2 個の並び（土台からの向き）と直角になり、開いた指が 1 個目に当たらない
    CUBE_LIST = [('blue', '青', (113, .223), +.02), ('green', '緑', (82, .24), -.02)]
    if os.environ.get('ONLY'): CUBE_LIST = [c for c in CUBE_LIST if c[0] == os.environ['ONLY']]   # 途中から再開（電源の入れ直しのあと）
    if os.environ.get('DONE'):
        for k in os.environ['DONE'].split(','): CST[k]['pos'] = [BOX_B, BOX_R + .02, BOX_H]   # 置き済みの立方体（CG に表示）   # 今の置き方：アームの正面の左右、約 26 cm（手先のカメラで確かめた）
    RESULTS = {}
    for (col, cname, cprior, cdr) in CUBE_LIST:
        COL[0] = col; done = False; ADJ.update({'cube_dx': 0.0, 'cube_dz': 0.0, 'grasp_dy': 0.0, 'place_dr': 0.0, 'place_db': 0.0})
        stage(f'■ {cname}の立方体')
        for attempt in range(1, 7):
            move(REST_UP, name='まっすぐ立つ'); REF = grab(3)
            a = REF; hc = None
            if hc:
                P = fitc.ray_plane(PAR, hc[0], hc[1], .015); gx, gz = w_to_lc(P)
                say(f'Mac の映像：立方体はおよそ 土台{s1_of(gx, gz):.0f}°、{math.hypot(gx, gz)*100:.0f} cm')
            else:
                gx, gz = .16, 0.0; say('Mac の映像では立方体が見えない（アームの陰）→ 手先のカメラで正面から探す')
            snap(a, '立方体を探す（Mac のカメラ）', marks=[(hc[0], hc[1], (255, 40, 40), '立方体？')] if hc else [])
            stage('2. 手先のカメラで立方体を探し、真上から位置を詰める')
            rg = math.hypot(gx, gz)
            sweep = [(r_ * math.cos(math.radians(b_)), -r_ * math.sin(math.radians(b_))) for r_ in (.26, .23, .29, .20, .17) for b_ in (0, -8, 8, -16, 16, -24, 24, -36, 36, -48, 48)]
            start = None
            if hc and rms < 40 and .12 <= rg <= .24: start = (gx, gz); say('  Mac の映像の見当から探す')
            elif True: start = tuple(LRN.get(f'cube_last_{col}', (cprior[1] * math.cos(math.radians(cprior[0] - 90)), -cprior[1] * math.sin(math.radians(cprior[0] - 90))))); say(f'  前回見つけた場所（土台 {s1_of(*start):.0f}°、{math.hypot(*start)*100:.0f} cm）から近い順に探す')
            if start: sweep.sort(key=lambda q: math.hypot(q[0] - start[0], q[1] - start[1])); tries = [start] + sweep
            else: tries = sweep
            if False: tries = [(gx, gz)] + [(math.hypot(gx, gz) * math.cos(math.radians(s1_of(gx, gz) - 90 + d)), -math.hypot(gx, gz) * math.sin(math.radians(s1_of(gx, gz) - 90 + d))) for d in (-12, 12, -24, 24)]
            found = None
            for (tx, tz) in tries:
                img, c, w, sl = wlook(tx, tz, '手先のカメラで探す')
                if c: found = w; snap(grab(), '手先のカメラで立方体を見つけた', inset=img, inset_marks=[(c[0], c[1], (255, 60, 60), '立方体')], inset_title='見つけた'); break
            if not found: say('手先のカメラでも見つからない'); advise('not_confirmed', {'searched_points': len(tries)}); continue
            x, z = found; confirmed = False
            for k in range(6):
                img, c, w, sl = wlook(x, z, f'真上から位置を詰める {k+1}')
                if not c: say('  見失った → 探し直す'); break
                mv = math.hypot(w[0] - x, w[1] - z); x, z = x + .45 * (w[0] - x), z + .45 * (w[1] - z)   # 全部動かすと行き過ぎて左右に振れた（実測）
                snap(grab(), f'真上から位置を詰める {k+1}：ずれ {mv*100:.1f} cm', inset=img, inset_marks=[(c[0], c[1], (255, 60, 60), '立方体'), (80, 60, (255, 255, 0), '中心')], inset_title=f'ずれ {mv*100:.1f} cm')
                if mv < .012:
                    # 確認：もう一枚撮って、同じ所に立方体が見えたらつかむ
                    img2, c2, w2, _ = wlook(x, z, '確認（もう一枚）')
                    if c2 and math.hypot(w2[0] - x, w2[1] - z) < .015:
                        confirmed = True; snap(grab(), '確認できた：手先のカメラで立方体が真下にある → つかむ', inset=img2, inset_marks=[(c2[0], c2[1], (255, 60, 60), '立方体')], inset_title='確認できた'); break
            if not confirmed: say('  手先のカメラで立方体を確認できない → つかまずに探し直す'); advise('not_confirmed', {'last_xz_cm': [round(x*100,1), round(z*100,1)]}); continue
            LRN[f'cube_last_{col}'] = [x, z]; save_learn(); CST[col]['pos'] = [round(s1_of(x, z)), math.hypot(x, z), 0]
            x += ADJ['cube_dx']; z += ADJ['cube_dz']
            r = math.hypot(x, z); s1 = round(s1_of(x, z)); pre, grasp, a3 = LC.grasp_poses(r); CUBEP[0] = [s1, r, 0]
            if grasp and ADJ['grasp_dy']:
                g2, _ = armlib.ik_best(r, .015 + ADJ['grasp_dy'], 30)
                if g2: grasp = g2; say(f'  助言に従い {ADJ["grasp_dy"]*100:+.1f} cm 低くつかむ')
            say(f'立方体の位置（手先のカメラで確認）：土台 {s1}°、{r*100:.1f} cm')
            if not grasp:
                g_, tg = armlib.ik_best(r, .015, 0); p_, tp = armlib.ik_best(r, .07, 0)
                if g_ and p_: grasp, pre = g_, p_; say(f'  近いので、手先を真下に向けてつかむ（傾き {tg}°）')
                else: say('この位置はつかめない'); break
            stage('3. 立方体をつかむ')
            move([s1, *pre, 90, 30], 2000, 'つかむ前の姿勢'); move([s1, *grasp, 90, 30], 1800, '降りる')
            rb = move([s1, *grasp, 90, 145], 1200, 'つかむ'); move([s1, *grasp, 90, 138], 400, '少しゆるめる')
            held = rb and 120 <= rb[5] <= 141
            if rb and rb[5] < 60:
                time.sleep(1.0); r2 = http('/arm/read', 5); say('  指の読み戻しを取り直す →', r2.strip())
                try: rb = [int(x) for x in r2.split()[1:7]]
                except Exception: pass
                held = rb and 120 <= rb[5] <= 141
            if rb and rb[5] < 60: raise SystemExit(f'指のサーボが動かない（閉じる指令で読み戻し {rb[5]}）→ 中止')
            if not held:
                say(f'  指の読み戻し {rb[5] if rb else "?"}＝空振り → 持ち上げずに指を開き、手先のカメラで見直す')
                move([s1, *grasp, 90, 30], 800, '指を開く'); move([s1, *pre, 90, 30], 2000, '上がる')
                advise('grasp_miss', {'finger_readback': rb[5] if rb else None, 'cube_base_deg': s1, 'cube_r_cm': round(r*100,1), 'grasp_pose': grasp}); continue
            HOLD[0] = True; CST[col]['held'] = True; upS, _ = armlib.ik_best(r, .12, 30); up = [s1, *upS, 90, 138]; move(up, 2500, '持ち上げる')
            a = grab(2); hc2 = None
            snap(a, f'持ち上げた：指の読み戻し {rb[5] if rb else "?"}（120〜141 ならつかんでいる）', marks=[(hc2[0], hc2[1], (255, 40, 40), '立方体')] if hc2 else [])
            if not held:
                say('  つかめていない → 指を開いて、もう一度探す'); move(up[:5] + [30], 600, '指を開く'); move(REST_UP, name='まっすぐ立つ'); continue
            BH = BOX_H; s1b = round(BOX_B + ADJ['place_db']); rr = BOX_R + cdr + ADJ['place_dr']
            if RESET: BH = 0.0; s1b = 87; rr = .207
            sd, td = armlib.ik_best(rr, BH + .03, 20); su, tu = armlib.ik_best(rr, BH + .09, 30)
            if not (sd and su): say('箱の場所に届かない'); break
            stage('5. 箱の上へ運んで置く')
            move([s1b, *up[1:]], 3500, '台の方へ回る'); move([s1b, *su, 90, 138], 2500, '台の上へ')
            move([s1b, *sd, 90, 138], 2500, '台の上へ降ろす'); HOLD[0] = False; CST[col]['held'] = False; CST[col]['pos'] = [s1b, rr, BH]; CUBEP[0] = [s1b, rr, BH]; move([s1b, *sd, 90, 110], 800, '放す（4.2 cm まで開く）'); move([s1b, *su, 90, 110], 2000, '上がる')
            if RESET: move(REST_UP, 3000, 'まっすぐに戻る'); LRN['cube_last'] = [rr * math.cos(math.radians(s1b - 90)), -rr * math.sin(math.radians(s1b - 90))]; save_learn(); done = True; break
            stage('6. 手先のカメラで、台の上に載ったかを確かめる')
            look, a3l, dist = LC.look_pose(max(rr, .141)); img = None; c = None; ring = 0.0
            if look:
                move([s1b, *look, 90, 30], 1800, '上から確かめる'); img = wshot(); c = wrist.find_cube(img) if img is not None else None
                if img is not None:
                    # 立方体（白い面）のかたまりを探し、そのまわりが青（本の上）かを見る。赤い絵だけの枠では白い面を見てしまう（実測で 10〜19%）
                    r_, g_, b_ = img[..., 0].astype(float), img[..., 1].astype(float), img[..., 2].astype(float); bl = (b_ > r_ + 35) & (b_ >= g_ - 10) & (b_ > 60)
                    nb = nd.binary_opening(~bl & (img.mean(2) > 110), iterations=2); lab, n = nd.label(nb)
                    if n:
                        sz = nd.sum(nb, lab, range(1, n + 1)); k = int(np.argmax(sz)) + 1
                        if sz[k - 1] > 300:
                            comp = lab == k; rg = nd.binary_dilation(comp, iterations=10) & ~comp; ring = float(bl[rg].mean()) if rg.any() else 0.0
                            if not c: ys, xs = np.nonzero(comp); c = (float(xs.mean()), float(ys.mean()), 0, (int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())))
            ok_w = bool(c) and ring > .5
            move(REST_UP, 3000, 'まっすぐに戻る'); AFT = grab(3)
            rr_, gg_, bb_ = REF[..., 0], REF[..., 1], REF[..., 2]; bm = (bb_ > rr_ + 30) & (bb_ > gg_ + 5) & (bb_ > 70); bm[:200] = False
            bm = nd.binary_opening(bm, iterations=3); lab_, n_ = nd.label(bm); mac_ok = False; mac_txt = '台が見えない'
            if n_:
                sz_ = nd.sum(bm, lab_, range(1, n_ + 1)); k_ = int(np.argmax(sz_)); sl_ = nd.find_objects(lab_)[k_]
                if sz_[k_] > 6000:   # 新しいカメラ（j5create、120°）では台が小さく写る（約 1 万画素）
                    bx0, by0, bx1, by1 = sl_[1].start, sl_[0].start, sl_[1].stop, sl_[0].stop
                    dm = np.abs(AFT - REF).sum(2) > 70; reg = np.zeros_like(dm); reg[max(0, by0 - 180):by1, bx0:bx1] = True; dm &= reg
                    dm = nd.binary_opening(dm, iterations=3); l2, n2 = nd.label(dm); mac_txt = '台の上に変化なし'
                    if n2:
                        s2 = nd.sum(dm, l2, range(1, n2 + 1)); k2 = int(np.argmax(s2)); ys_, xs_ = np.nonzero(l2 == k2 + 1)
                        if s2[k2] > 700 and bx0 <= xs_.mean() <= bx1 and by0 - 30 <= ys_.max() <= by1: mac_ok = True; mac_txt = f'台の上に新しい物（{int(s2[k2])} 画素）'
                        else: mac_txt = f'変化はあるが台の上ではない（{int(s2[k2])} 画素）'
            say(f'  Mac のカメラ：{mac_txt}')
            ok = mac_ok or ok_w
            say(f'  手先のカメラ：立方体 {"見えた" if c else "見えない"}、まわりの青 {ring*100:.0f}% → ' + ('台の上' if ok else '台の上ではない'))
            a = AFT
            snap(a, '確かめる：立方体は台の上（手先のカメラ）' if ok else '確かめる：台の上に見えない', inset=img, inset_marks=[(c[0], c[1], (255, 60, 60), '立方体')] if c else [], inset_title=f'まわりの青 {ring*100:.0f}%')
            say('結果：' + ('立方体は台の上にある' if ok else '台の上に見えない'))
            if not ok:
                LRN[f'cube_last_{col}'] = [rr * math.cos(math.radians(s1b - 90)), -rr * math.sin(math.radians(s1b - 90))]; save_learn()   # 落ちたなら台のそば → そこから探す
                advise('place_fail', {'cube_seen': bool(c), 'blue_around_pct': round(ring * 100), 'mac_camera': mac_txt, 'place_base_deg': s1b, 'place_r_cm': round(rr * 100, 1), 'book_center': [BOX_B, round(BOX_R * 100, 1)]}); continue
            if ok: done = True; break
        RESULTS[col] = done; say(f'{cname}の立方体：' + ('台の上' if done else '未完了'))
        if not done: break
    done = all(RESULTS.get(c[0]) for c in CUBE_LIST)
    stage('完了：2 個とも台の上' if done else '未完了'); say('完了' if done else '未完了')
finally:
    GIVEUP[0] = True   # 後始末では待ち続けない
    try: move(REST_UP if CUR[5] <= 40 else CUR[:5] + [30], 2500, '終わりの姿勢')
    except Exception as e: say('終わりの姿勢に失敗', e)
    time.sleep(1.5)
    try: ff.stdin.write(b'q'); ff.stdin.flush(); ff.wait(10)
    except Exception: ff.kill()
    json.dump(LOG, open(AD + '/log.json', 'w'), ensure_ascii=False, indent=1); json.dump(POSES, open(AD + '/poses.json', 'w')); json.dump(LOGADV, open(AD + '/advice.json', 'w'), ensure_ascii=False, indent=1)
    try: os.remove(LOCK)
    except Exception: pass
