# 手先のカメラ（板の UVC、160x120 RGB565）
import math, re, time, urllib.request
import numpy as np
from scipy import ndimage as nd
B = 'http://192.168.3.101'
H0, L, L3 = .1075, .08285, .07385
CAM_ALONG, CAM_UP, FOV, CUBE = .0625, .032, 60.0, .030
def get(path, to=8):
    t_end = time.time() + 60
    while True:
        try: return urllib.request.urlopen(B + path, timeout=to).read()
        except Exception:
            if time.time() > t_end: raise
            time.sleep(5)
def cam_on():
    for _ in range(5):
        st = get(f'/cam?w=160&t={time.time()*1000:.0f}').decode('ascii', 'ignore').strip()
        if st.endswith(('streaming', 'idle')): break
        time.sleep(2)
    if 'streaming' in st: return 'streaming'
    if st.endswith('idle'):
        get('/cam/start?frame=3&fps=10', 15); time.sleep(3); return 'started'
    return 'no answer: ' + st[:40]
def frames():
    m = re.search(r'frames=(\d+)', get(f'/cam/stat?t={time.time()*1000:.0f}').decode('ascii', 'ignore')); return int(m.group(1)) if m else -1
def shot():
    """アームが止まってからの新しいコマ → (120,160,3) 0..255"""
    n0, t_end = frames(), time.time() + 6
    while time.time() < t_end and not (n0 >= 0 and frames() > n0 + 1): time.sleep(.3)
    hdr = get(f'/cam?w=160&t={time.time()*1000:.0f}').decode('ascii', 'ignore').split()
    if len(hdr) < 6 or hdr[5] != 'streaming' or hdr[4] == '0': return None
    buf = b''
    while len(buf) < 38400:
        p = get(f'/cam?w=160&off={len(buf)}&t={time.time()*1000:.0f}')
        if not p: return None
        buf += p
    v = np.frombuffer(buf[:38400], '<u2').reshape(120, 160).astype(np.int32)
    return np.stack([((v >> 11) & 31) * 255 / 31, ((v >> 5) & 63) * 255 / 63, (v & 31) * 255 / 31], 2)
def find_cube(img):
    """上から見た立方体：上面の黒い模様（白い紙の上の濃い塊）か赤いハート → 中心 (u,v)"""
    r, g, b = img[..., 0], img[..., 1], img[..., 2]; gray = img.mean(2); sat = img.max(2) - img.min(2)
    ref = np.median(gray)
    dark = (gray < ref * .45) & (sat < 60)
    red = (r > 70) & (r > g * 1.4) & (r > b * 1.5)
    m = nd.binary_closing(dark | red, iterations=2); lab, n = nd.label(m)
    best = None
    for i, sl in enumerate(nd.find_objects(lab)):
        s = int((lab[sl] == i + 1).sum()); h = sl[0].stop - sl[0].start; w = sl[1].stop - sl[1].start
        if s < 25 or w > 110 or h > 100: continue
        if sl[0].start == 0 and sl[0].stop == 120: continue
        ys, xs = np.where(lab[sl] == i + 1)
        c = (float(xs.mean() + sl[1].start), float(ys.mean() + sl[0].start), s, (sl[1].start, sl[0].start, sl[1].stop, sl[0].stop))
        if best is None or s > best[2]: best = c
    return best
def cam_frame(s1, s):
    r_ = math.radians
    A1 = r_(90 - s[0]); A2 = A1 + r_(90 - s[1]); A3r = A2 + r_(90 - s[2]); yaw = r_(s1 - 90)
    f = (math.cos(yaw), 0, -math.sin(yaw)); l = (math.sin(yaw), 0, math.cos(yaw))
    d = lambda A: (f[0] * math.sin(A), math.cos(A), f[2] * math.sin(A))
    P2 = tuple(p + q * L for p, q in zip((0, H0, 0), d(A1))); P3 = tuple(p + q * L for p, q in zip(P2, d(A2)))
    d3 = d(A3r)
    up = (-(d3[1] * l[2] - d3[2] * l[1]), -(d3[2] * l[0] - d3[0] * l[2]), -(d3[0] * l[1] - d3[1] * l[0]))
    n = math.sqrt(sum(x * x for x in up)); up = tuple(x / n for x in up)
    c = tuple(P3[i] + d3[i] * CAM_ALONG + up[i] * CAM_UP for i in range(3))
    return c, d3, l, up
def world_of(u, v, s1, s, W=160, H=120, height=CUBE):
    """手先のカメラの画素 → 机の上の高さ height の点。locate.py の座標（x 前、z 横）"""
    c, d3, l, up = cam_frame(s1, s); f = (W / 2) / math.tan(math.radians(FOV / 2))
    ray = tuple(d3[k] + l[k] * (u - W / 2) / f + up[k] * (H / 2 - v) / f for k in range(3))
    t = (height - c[1]) / ray[1]; return c[0] + ray[0] * t, c[2] + ray[2] * t
