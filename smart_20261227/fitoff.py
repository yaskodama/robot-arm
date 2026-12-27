import json, math, sys, numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot
H, L, L3 = .1075, .08285, .07385; W_, H_ = 1920, 1080
S = json.load(open(sys.argv[1]))[int(sys.argv[2]):]
def fk(p, d, sgn):
    A1 = math.radians(90 - p[1]); A2 = A1 + math.radians(90 - p[2]); A3 = A2 + math.radians(90 - p[3])
    r = L*math.sin(A1)+L*math.sin(A2)+(L3+d)*math.sin(A3); z = H+L*math.cos(A1)+L*math.cos(A2)+(L3+d)*math.cos(A3)
    ph = math.radians((p[0]-90)*sgn); return [r*math.sin(ph), r*math.cos(ph), z]
def proj(x, P):
    R = Rot.from_rotvec(x[:3]).as_matrix(); Pc = (R @ np.asarray(P).T).T + x[3:6]
    return np.stack([x[6]*Pc[:,0]/Pc[:,2]+W_/2, x[6]*Pc[:,1]/Pc[:,2]+H_/2], 1)
uv = np.array([q[:2] for _, q in S])
for sgn in (1, -1):
  for f0 in (1000, 1400, 1800):
    for yaw0 in (0, math.pi):
        Rc = Rot.from_euler('xyz', [-math.pi/2-.12, 0, yaw0]).inv(); C = np.array([0, .5 if yaw0 == 0 else -.5, .1])
        x0 = np.r_[Rc.as_rotvec(), -Rc.as_matrix()@C, f0, .06]
        res = lambda x: (proj(x, [fk(p, x[7], sgn) for p, _ in S]) - uv).ravel()
        s = least_squares(res, x0, bounds=([-7]*3+[-3]*3+[800, .0], [7]*3+[3]*3+[2600, .12]))
        C = -Rot.from_rotvec(s.x[:3]).as_matrix().T @ s.x[3:6]
        print(sgn, f0, round(yaw0,1), 'rms', round(math.sqrt(np.mean(s.fun**2)),1), 'f', round(s.x[6]), 'd', round(s.x[7],3), 'C', (C*100).round(1))
