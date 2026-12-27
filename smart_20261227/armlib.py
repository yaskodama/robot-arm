import math
H, L, L3, LG = .1075, .08285, .07385, .083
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
