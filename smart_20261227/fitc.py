import json, math, sys, numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot
H, L, L3 = .1075, .08285, .07385; W_, H_ = 1920, 1080
def fk(p, d, sgn=-1):
    A1 = math.radians(90 - p[1]); A2 = A1 + math.radians(90 - p[2]); A3 = A2 + math.radians(90 - p[3])
    r = L*math.sin(A1)+L*math.sin(A2)+(L3+d)*math.sin(A3); z = H+L*math.cos(A1)+L*math.cos(A2)+(L3+d)*math.cos(A3)
    ph = math.radians((p[0]-90)*sgn); return np.array([r*math.sin(ph), r*math.cos(ph), z])
def cam(x):
    """x = [cx, cy, cz, yaw, pitch, roll, f]：カメラの位置と向き（yaw=0 で -Y を向く）"""
    C = x[:3]; R = Rot.from_euler('ZXY', [x[3], x[4], x[5]])   # 世界→？ 下で組む
    fwd = R.apply([0, -1, 0]); right = R.apply([-1, 0, 0]); up = R.apply([0, 0, 1]); down = -up
    M = np.stack([right, down, fwd]); return C, M, x[6]
def proj(x, P):
    C, M, f = cam(x); Pc = (M @ (np.asarray(P) - C).T).T
    return np.stack([f*Pc[:,0]/Pc[:,2]+W_/2, f*Pc[:,1]/Pc[:,2]+H_/2], 1)
def ray_plane(x, u, v, h):
    C, M, f = cam(x); d = M.T @ np.array([(u-W_/2)/f, (v-H_/2)/f, 1]); lam = (h - C[2]) / d[2]; return C + lam*d
def fit(S, d=.083, extra=()):
    uv = np.array([q[:2] for _, q in S] + [e[1] for e in extra]); P = [fk(p, d) for p, _ in S] + [e[0] for e in extra]
    best = None
    for cy in (.4, .7, 1.0):
        for cx in (-.15, 0, .15):
            x0 = [cx, cy, .1, 0, -.1, 0, 1500]
            s = least_squares(lambda x: (proj(x, P) - uv).ravel(), x0, bounds=([-.6, .2, .02, -1.2, -.8, -.4, 900], [.6, 1.6, .35, 1.2, .5, .4, 2400]))
            r = math.sqrt(np.mean(s.fun**2))
            if best is None or r < best[0]: best = (r, s.x, np.hypot(*(s.fun.reshape(-1,2).T)))
    return best
def fit_robust(S, d=.083, extra=(), max_drop=3, target=15):
    """誤差の大きい点を一つずつ除く（背景の動きなどで指先を取り違えた点）"""
    S = list(S); dropped = 0; best = fit(S, d, extra)
    while best[0] > target and dropped < max_drop and len(S) > 5:
        e = best[2][:len(S)]; S.pop(int(np.argmax(e))); dropped += 1; best = fit(S, d, extra)
    return best[0], best[1], best[2], dropped
if __name__ == '__main__':
    S = json.load(open(sys.argv[1]))[int(sys.argv[2]):]
    for d in (.05, .083):
        r, x, e = fit(S, d); print(d, 'rms', round(r,1), 'C', (x[:3]*100).round(1), 'yaw/pitch/roll', np.degrees(x[3:6]).round(1), 'f', round(x[6]), 'err', e.round(0))
