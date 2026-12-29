"""reBot B601-RS의 모터 7개 위치를 읽기만 한다. 모터를 켜는 명령(enable, MIT, 위치 명령)은 보내지 않는다.

맥:   export DYLD_FALLBACK_LIBRARY_PATH="$PWD/PCBUSB"; python read_rs.py
리눅스: sudo ip link set can0 up type can bitrate 1000000; python read_rs.py
"""
import math
import sys

from motorbridge import Controller

# Seeed 플러그인(lerobot_robot_seeed_b601) RS 설정과 같은 값
JOINTS = [  # (이름, 모터 ID, 모델, 방향)
    ("shoulder_pan", 1, "rs-06", 1.0),
    ("shoulder_lift", 2, "rs-06", 1.0),
    ("elbow_flex", 3, "rs-06", -1.0),
    ("wrist_flex", 4, "rs-00", -1.0),
    ("wrist_yaw", 5, "rs-00", -1.0),
    ("wrist_roll", 6, "rs-00", 1.0),
    ("gripper", 7, "rs-00", 6.0),
]
HOST_ID = 0xFD          # 스캔에서 feedback_id=0xFD로 대답했다
MECH_POS = 0x7019       # 기계 위치 (rad), 스캔도 이 값을 읽어 대답을 확인한다
VBUS = 0x701C           # 모터가 받는 전압 (V)

channel = sys.argv[1] if len(sys.argv) > 1 else "can0"
ctrl = Controller(channel=channel)
try:
    print(f"{'관절':<14}{'ID':>3}{'모터 각도':>11}{'관절 각도':>11}{'전압':>8}")
    for name, mid, model, sign in JOINTS:
        m = ctrl.add_robstride_motor(mid, HOST_ID, model)
        try:
            rad = m.robstride_get_param_f32(MECH_POS, timeout_ms=300)
            volt = m.robstride_get_param_f32(VBUS, timeout_ms=300)
            deg = math.degrees(rad)
            print(f"{name:<14}{mid:>3}{deg:>10.1f}°{deg * sign:>10.1f}°{volt:>7.1f}V")
        except Exception as e:  # 대답이 없으면 다음 모터로
            print(f"{name:<14}{mid:>3}   대답 없음 ({type(e).__name__})")
finally:
    ctrl.close()
