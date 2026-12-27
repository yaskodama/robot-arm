import json, math, sys, numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot
exec(open('fitoff.py').read().split('uv = np.array')[0].replace("S = json.load(open(sys.argv[1]))[int(sys.argv[2]):]","S = json.load(open(sys.argv[1]))[int(sys.argv[2]):]"))
uv = np.array([q[:2] for _, q in S]); best=[]
for sgn in (1,-1):
  for f in (1100, 1400, 1700, 2100):
    for d in (.05, .083):
      bb=None
      for yaw in np.linspace(-math.pi, math.pi, 8, endpoint=False):
        for dist in (.5, .9):
          Rc = Rot.from_euler('xyz', [-math.pi/2-.08, 0, yaw]).inv(); C = np.array([-dist*math.sin(yaw), dist*math.cos(yaw), .12])
          # カメラは原点（土台）を向く
          x0 = np.r_[Rc.as_rotvec(), -Rc.as_matrix()@C]
          res = lambda x: (proj(np.r_[x, f, d], [fk(p, d, sgn) for p, _ in S]) - uv).ravel()
          s = least_squares(res, x0)
          r = math.sqrt(np.mean(s.fun**2)); Cc = -Rot.from_rotvec(s.x[:3]).as_matrix().T @ s.x[3:6]
          if bb is None or r < bb[0]: bb=(r, Cc)
      print(sgn, f, d, 'rms', round(bb[0],1), 'C', (bb[1]*100).round(1))
