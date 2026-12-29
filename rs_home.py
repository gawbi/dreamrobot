"""B601-RS: 앉은 자세 -> 시작 자세(HOME_DEG, 15도/초) -> 2초 -> 앉은 자세 -> 힘 뺌.
오류가 나면 앉은 자세로 돌아가려 하지 않고 그 자리에서 붙잡은 채 알린다(사람이 받친 뒤 Ctrl+C)."""
import time

import numpy as np

import run_dream as rd

arm = rd.open_arm()
q0, g0 = rd.reading(arm)
print("앉음:", np.degrees(q0).round(1), flush=True)
try:
    rd.move_to(arm, np.radians(rd.HOME_DEG), g0)
    q, _ = rd.reading(arm); print("시작 자세:", np.degrees(q).round(1), "목표", rd.HOME_DEG, flush=True)
    time.sleep(2)
    rd.move_to(arm, q0, g0)
    q, _ = rd.reading(arm); print("돌아옴:", np.degrees(q).round(1), flush=True)
    arm.torque_off(); print("힘 뺌. 끝.")
except BaseException:
    print("오류: 그 자리에서 붙잡고 있다. 팔을 받친 뒤 Ctrl+C", flush=True)
    raise
