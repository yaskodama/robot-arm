# 手先のカメラを上下に動かして撮った二枚から、見ている面の高さを求める（運動視差）
import math, numpy as np, sys
sys.path.insert(1, '/Users/kodamay/dofbot_pi5')
import locate as LC, wrist
LC.load_geo()
W, H = 160, 120; F = (W / 2) / math.tan(math.radians(wrist.FOV / 2))
def look_at(r, dist, aim_h=.015):
    """点（土台から r、高さ aim_h）を、カメラから dist の所から見る姿勢 (s2,s3,s4)"""
    for a3 in range(180, 109, -5):
        a = math.radians(a3); d3 = (math.sin(a), math.cos(a)); up = (-math.cos(a), math.sin(a))
        c = (r - d3[0] * dist, aim_h - d3[1] * dist)
        s = LC.ik(c[0] - d3[0] * LC.CAM_ALONG - up[0] * LC.CAM_UP, c[1] - d3[1] * LC.CAM_ALONG - up[1] * LC.CAM_UP, a3)
        if s and LC.low_point(s) >= 0.04: return s
    return None
def ray(s1, s, u, v):
    c, d3, l, up = wrist.cam_frame(s1, s)
    d = np.array([d3[k] + l[k] * (u - W / 2) / F + up[k] * (H / 2 - v) / F for k in range(3)]); return np.array(c), d
def proj(s1, s, P):
    c, d3, l, up = [np.array(x) for x in wrist.cam_frame(s1, s)]; q = P - c
    z = q @ d3; return W / 2 + F * (q @ l) / z, H / 2 - F * (q @ up) / z
def height(imgA, sA, imgB, sB, s1):
    gA = imgA.mean(2); gB = imgB.mean(2)
    us, vs = np.meshgrid(np.arange(24, 136, 3), np.arange(18, 102, 3)); us = us.ravel(); vs = vs.ravel()
    a = gA[vs, us]
    if a.std() < 4: return None, 0.0, float(a.std())       # 模様がない（無地の紙）
    best = (None, -1)
    for h in np.arange(0, .14, .004):
        bv = []
        for u, v in zip(us, vs):
            c, d = ray(s1, sA, u, v); t = (h - c[1]) / d[1]; P = c + d * t
            ub, vb = proj(s1, sB, P)
            if not (0 <= ub < W - 1 and 0 <= vb < H - 1): bv.append(np.nan); continue
            x0, y0 = int(ub), int(vb); fx, fy = ub - x0, vb - y0
            bv.append(gB[y0, x0] * (1 - fx) * (1 - fy) + gB[y0, x0 + 1] * fx * (1 - fy) + gB[y0 + 1, x0] * (1 - fx) * fy + gB[y0 + 1, x0 + 1] * fx * fy)
        bv = np.array(bv); k = ~np.isnan(bv)
        if k.sum() < 60: continue
        x, y = a[k] - a[k].mean(), bv[k] - bv[k].mean(); ncc = float((x * y).sum() / math.sqrt((x * x).sum() * (y * y).sum() + 1e-9))
        if ncc > best[1]: best = (float(h), ncc)
    return best[0], best[1], float(a.std())
