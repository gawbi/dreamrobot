"""목표 손끝 위치(m)와 아래로 숙인 각도로 관절(도)을 구한다. pan/yaw/roll은 주어진 값 그대로."""
import sys, numpy as np
from scipy.optimize import least_squares
from fk import tip
x, y, z, pitch = map(float, sys.argv[1:5])  # pitch: 손끝이 아래로 향하는 정도(도, 90 = 수직 아래)
pan, yaw, roll = float(sys.argv[5]), float(sys.argv[6]), float(sys.argv[7])
q0 = np.array([float(v) for v in sys.argv[8:11]])  # lift, elbow, flex 시작값
want = np.array([np.cos(np.radians(pitch)), 0, -np.sin(np.radians(pitch))])
def f(v):
    p, d = tip([pan, v[0], v[1], v[2], yaw, roll])
    return np.concatenate([(p - [x, y, z]) * 10, (d - want) * 0.5])
r = least_squares(f, q0, bounds=([-165, -175, -75], [-5, -5, 85]))
q = [pan, *r.x, yaw, roll]
p, d = tip(q)
print(" ".join(f"{v:.1f}" for v in q), "| 손끝", p.round(3), "방향", d.round(2))
