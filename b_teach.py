"""B안(고정 데모) 자세 가르치기: 모터는 꺼 둔 채(힘 없음) 사람이 팔을 잡고 있는 자세를 읽어 data/b_poses.json에 이름으로 저장한다.

    .venv/bin/python b_teach.py above   # 피카츄 위 8~10cm, 그리퍼 벌림
    .venv/bin/python b_teach.py grasp   # 그리퍼 손가락 사이에 피카츄
값은 run_dream과 같은 DM 부호(도)다.
"""
import json, math, pathlib, sys

from motorbridge import Controller

import run_dream as rd

name = sys.argv[1]
c = Controller(channel=rd.RS_CHANNEL)
try:
    deg = []
    for i in range(1, 8):
        m = c.add_robstride_motor(i, 0xFD, "rs-06" if i <= 3 else "rs-00")
        deg.append(-math.degrees(m.robstride_get_param_f32(rd.MECH_POS, timeout_ms=300)))
finally:
    c.close()
deg[6] = (deg[6] + 180) % 360 - 180
f = rd.HERE / "data/b_poses.json"
poses = json.loads(f.read_text()) if f.exists() else {}
poses[name] = [round(d, 1) for d in deg[:6]]
f.write_text(json.dumps(poses, indent=1))
print(name, "저장(도):", poses[name], "그리퍼", round(deg[6], 1))
