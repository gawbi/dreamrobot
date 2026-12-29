"""B안 고정 데모: 앉음 -> 시작 자세 -> 피카츄 위(above) -> 집는 자리(grasp, 느리게) -> 쥐기 -> 위로 들기 -> 2초 -> 놓기 -> 시작 자세 -> 앉음 -> 힘 뺌.
자세는 b_teach.py로 가르친 data/b_poses.json. Ctrl+C면 그 자리에서 멈춘다(힘 유지)."""
import json, time

import numpy as np

import run_dream as rd

P = {k: np.radians(v) for k, v in json.loads((rd.HERE / "data/b_poses.json").read_text()).items()}
arm = rd.open_arm()


def hold_grip(q, g, s):
    for _ in range(int(s * rd.SEND_HZ)):
        arm.write(q, g); time.sleep(1 / rd.SEND_HZ)


home = np.radians(rd.HOME_DEG)
print("시작 자세", flush=True); rd.move_to(arm, home, 1.0)
print("피카츄 위", flush=True); rd.move_to(arm, P["above"], 1.0)
print("집는 자리", flush=True); rd.move_to(arm, P["grasp"], 1.0, deg_s=8)
print("쥐기", flush=True); hold_grip(P["grasp"], 0.0, 1.5)
print("쥔 값:", round(rd.reading(arm)[1], 3), flush=True)
print("들기", flush=True); rd.move_to(arm, P["above"], 0.0, deg_s=8)
hold_grip(P["above"], 0.0, 2.0)
drop = P.get("drop", P["above"])  # 세 번째로 가르친 놓는 자리가 있으면 거기서 놓는다
if "drop" in P:
    print("놓는 자리로", flush=True); rd.move_to(arm, drop, 0.0, deg_s=10)
print("놓기", flush=True); hold_grip(drop, 1.0, 1.5)
print("시작 자세", flush=True); rd.move_to(arm, home, 1.0)
rd.move_to(arm, np.zeros(6), 1.0)
arm.torque_off(); print("끝. 힘 뺌", flush=True)
