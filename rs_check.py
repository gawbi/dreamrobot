"""B601-RS 첫 구동 점검. 앉은 자세에서 사람이 옆에 있을 때만 돌린다.

    cd /home/ga/드림로봇 && .venv/bin/python rs_check.py [--hold]

1) 켜서 지금 자세를 붙잡는다(영점 검사, 켠 뒤 피드백 검사 포함)  2) wrist_roll +10도 갔다 오기(10도/초)
3) 그리퍼 반쯤 벌렸다 닫기  4) 앉은 자세 그대로 힘을 뺀다. --hold면 1)만 하고 3초 뒤 힘을 뺀다.
Ctrl+C나 오류가 나면 그 자리에서 힘을 뺀다(앉은 자세 근처라 떨어지지 않는다).
"""
import sys
import time

import numpy as np

import run_dream as rd


def show(arm, label):
    q, g = rd.reading(arm)
    print(f"{label}: 관절(도) {np.degrees(q).round(1)} 그리퍼 {g:.2f}", flush=True)
    return q, g


arm = rd.open_arm()
try:
    q0, g0 = show(arm, "켬, 붙잡는 중")
    time.sleep(3)
    show(arm, "3초 뒤")
    if "--hold" not in sys.argv:
        q = q0.copy(); q[5] += np.radians(10)
        rd.move_to(arm, q, g0, deg_s=10); show(arm, "wrist_roll +10")
        rd.move_to(arm, q0, g0, deg_s=10); show(arm, "제자리")
        for g in (0.5, 0.0):
            for _ in range(int(1.5 * rd.SEND_HZ)):
                arm.write(q0, g); time.sleep(1 / rd.SEND_HZ)
            show(arm, f"그리퍼 {g}")
finally:
    arm.torque_off()
    print("힘 뺌. 끝.")
