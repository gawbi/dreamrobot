"""관절(도, DM 부호) -> 손끝 위치(m, 팔 받침 기준). b601_dm.urdf, 손끝 = link6 + z 0.135."""
import sys, numpy as np, yourdfpy
U = yourdfpy.URDF.load("/home/ga/드림로봇/.venv/lib/python3.12/site-packages/dream_ik/assets/b601_dm.urdf")
def tip(deg):
    U.update_cfg({f"joint{i+1}": np.radians(d) for i, d in enumerate(deg)})
    T = U.get_transform("link6", U.base_link)
    return (T @ np.array([0, 0, 0.13539, 1]))[:3], T[:3, 2]
if __name__ == "__main__":
    p, z = tip([float(x) for x in sys.argv[1:7]])
    print("손끝 xyz(m)", p.round(3), "손끝 방향", z.round(2))
