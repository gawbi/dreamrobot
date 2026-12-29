"""Dream-1 기본 모델로 reBot 한 팔을 한 묶음씩 움직인다. 사람이 터미널에서 직접 돌린다.

    cd /home/ga/드림로봇 && .venv/bin/python run_dream.py ["지시문"]

묶음마다 모델이 낸 동작을 요약해 보여 주고, Enter를 눌러야 그만큼만 움직인다. q는 끝내기.
Ctrl+C는 그 자리에서 멈춘다(자세 유지). 끝낼 때는 앉은 자세로 천천히 돌아간 뒤 토크를 끈다.
모델 출력은 그대로 믿지 않는다: check_chunk()가 속도, 작업 상자, 관절 한계, 튐을 검사한다.
자가 검사: .venv/bin/python run_dream.py --selftest
"""
import importlib.util
import math
import pathlib
import sys
import time
import types

import numpy as np

HERE = pathlib.Path(__file__).parent
PORT = "/dev/serial/by-id/usb-HDSC_CDC_Device_00000000050C-if00"
RS_CHANNEL = "can0"  # B601-RS: UTC-T01 어댑터. 꽂을 때마다 sudo ip link set can0 up type can bitrate 1000000
MECH_POS = 0x7019  # RobStride 기계 위치(rad) 파라미터
# RS 그리퍼의 (닫힘, 벌림), DM과 같은 부호(read_rs.py의 모터 각도에 -1을 곱한 값)
RS_JAW_DEG = (0.0, -155.0)  # 닫힘은 0: 더 조이면 각도가 한 바퀴 넘어간 값으로 읽힌다. 12-15 잼: 닫힘 -1~0, 손으로 끝까지 벌려 잡은 값 162.7(순간 182.6). 끝에 닿지 않게 155
PROMPT ="pick up the blue bottle with the black cap and put it in the yellow basket"
MOTORS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw", "wrist_roll")

# 시작 자세: 큐웬로봇의 관찰 자세(모터 각도, 도). 손목 카메라가 책상을 내려다본다.
# 큐웬로봇 GUI가 붙잡고 있을 때 실제로 읽힌 값이다(명령값이 아니다). 이 자세에서 약통과 바구니가 한 화면에 든다.
HOME_DEG = (-0.1, -38.1, -70.7, 62.3, 2.2, -5.1)
# 우리 그리퍼의 모터 각도(닫힘, 벌림). 손으로 끝까지 닫고 벌려 잰 값은 -0.8, -314.6도다.
# 닫힘은 조금 더 조이게 5도, 벌림은 끝에 닿지 않게 -310도로 둔다. 힘은 드라이버가 제한한다.
JAW_DEG = (5.0, -310.0)
# 쥐는 힘: 그리퍼 모터 최대 토크에 대한 비율. 예시 드라이버의 0.3은 약통이 찌그러질 만큼 세다.
GRIP_TORQUE = 0.15
# 앉은 자세에서 관절이 이보다 벗어나 읽히면 영점이 풀린 것으로 보고 시작하지 않는다 (도)
SIT_TOL_DEG = 25.0  # 영점이 풀리면 178도, 359도처럼 크게 어긋난다. 조금 들린 채 앉은 것은 통과시킨다

# 안전 한도
MAX_JOINT_DEG_S = 70.0  # 관절 최고 속도
MAX_EE_M_S = 0.30  # 손끝 최고 속도. 문서 권고(0.6)의 절반
MAX_PLAY_S = 4.0  # 한 번에 움직이는 시간. 길면 서버가 세션을 끊는다
MOVE_DEG_S = 15.0  # 앉은 자세 <-> 시작 자세 이동 속도
JUMP_DEG = 10.0  # 묶음 첫 줄이 지금 자세에서 이보다 멀면 거부
MARGIN_DEG = 5.0  # 관절 한계에서 이만큼 안쪽까지만
LIMITS_DEG = ((-145, 145), (-170, 0), (-180, 0), (-80, 90), (-90, 90), (-130, 130))  # b601_dm.urdf
# 손끝(TCP)이 있어도 되는 상자, 팔 받침 기준 m (x 앞, y 왼, z 위). z 아래는 책상에 닿지 않는 높이.
BOX = ((0.05, 0.50), (-0.30, 0.30), (-0.01, 0.45))
EXEC_ROWS = 24  # 한 묶음 48줄 중 앞의 이만큼만 실행하고 다시 본다
SEND_HZ = 50

LEFT_REST = [0.001, -0.0547, -0.0752, 0.0086, -0.0181, 0.0]  # 없는 왼팔
EMB = {"state": {"right_arm": [0, 6], "right_gripper": [6, 7], "left_arm": [7, 13], "left_gripper": [13, 14],
                 "right_eef_xyz": [14, 17], "right_eef_rot6": [17, 23], "right_grip": [23, 24],
                 "left_eef_xyz": [24, 27], "left_eef_rot6": [27, 33], "left_grip": [33, 34]},
       "action": {"right_eef_xyz": [0, 3], "right_eef_rot6": [3, 9], "right_grip": [9, 10], "left_eef_xyz": [10, 13],
                  "left_eef_rot6": [13, 19], "left_grip": [19, 20], "left_arm": [20, 26], "right_arm": [26, 32]},
       "video": {"head": "observation.images.top", "wrist_l": "observation.images.left", "wrist_r": "observation.images.right"},
       "head_camera": "head"}


def check_chunk(qr, xyz, q_now, limits_deg=LIMITS_DEG, box=BOX, names=MOTORS):
    """모델이 낸 묶음을 검사해 (실행할 줄, 늘림 배수, 메모)를 돌려준다. 실행하면 안 되면 ValueError.

    qr: [줄, n+1] 관절(rad) + 그리퍼. xyz: [줄, 3] 손끝 위치(m). q_now: 지금 관절(rad) n개 (reBot 6, SO-101 5).
    늘림 배수 s는 재생을 s배 느리게 해서 관절·손끝 속도를 한도 아래로 맞춘다.
    limits_deg, box, names는 팔마다 다르다(기본값은 reBot).
    """
    qr, xyz, q_now = np.asarray(qr, float), np.asarray(xyz, float), np.asarray(q_now, float)
    n = len(q_now)
    if not (np.isfinite(qr).all() and np.isfinite(xyz).all()):
        raise ValueError("숫자가 아닌 값이 있다")
    jump = np.degrees(np.abs(qr[0, :n] - q_now)).max()
    if jump > JUMP_DEG:
        raise ValueError(f"첫 줄이 지금 자세에서 {jump:.1f}도 떨어져 있다")
    lo = np.radians([l + MARGIN_DEG for l, _ in limits_deg])
    hi = np.radians([h - MARGIN_DEG for _, h in limits_deg])
    rows, note = min(EXEC_ROWS, len(qr)), ""
    for i in range(rows):
        out_joint = (qr[i, :n] < lo) | (qr[i, :n] > hi)
        out_box = [not a <= v <= b for v, (a, b) in zip(xyz[i], box)]
        if out_joint.any() or any(out_box):
            what = [names[j] for j in np.flatnonzero(out_joint)] + [f"손끝 {'xyz'[j]}={xyz[i][j]:.3f}" for j in range(3) if out_box[j]]
            rows, note = i, f"{i}번째 줄에서 한도를 벗어나 그 앞까지만: {', '.join(what)}"
            break
    if rows < 2:
        raise ValueError(note or "실행할 줄이 없다")
    path = np.vstack([q_now, qr[:rows, :n]])
    joint_speed = np.degrees(np.abs(np.diff(path, axis=0))).max() * 20  # 20줄/초 기준
    ee_speed = np.linalg.norm(np.diff(xyz[:rows], axis=0), axis=1).max() * 20 if rows > 1 else 0.0
    slow = max(1.0, joint_speed / MAX_JOINT_DEG_S, ee_speed / MAX_EE_M_S)
    return rows, slow, note


def selftest():
    q0 = np.radians(HOME_DEG)
    xyz = np.tile([0.2, 0.0, 0.2], (48, 1))
    still = np.tile(np.append(q0, 1.0), (48, 1))
    assert check_chunk(still, xyz, q0) == (EXEC_ROWS, 1.0, "")
    fast = still.copy(); fast[:, 0] += np.radians(np.arange(48) * 3 * MAX_JOINT_DEG_S / 20)  # 한도의 3배 속도
    assert abs(check_chunk(fast, xyz, q0)[1] - 3.0) < 1e-6  # 3배 느리게 재생해 한도에 맞춘다
    low = xyz.copy(); low[10:, 2] = -0.05  # 10번째 줄부터 책상 아래
    rows, _, note = check_chunk(still, low, q0)
    assert rows == 10 and "손끝 z" in note
    far = still.copy(); far[:, 1] -= np.radians(30)  # 첫 줄이 30도 튐
    for bad in (far, np.full_like(still, np.nan)):
        try:
            check_chunk(bad, xyz, q0); raise AssertionError("거부했어야 한다")
        except ValueError:
            pass
    lim = still.copy(); lim[5:, 3] = np.radians(88)  # wrist_flex 한계(90) 여유 안쪽
    assert check_chunk(lim, xyz, q0)[0] == 5
    q5 = np.radians([10, -60, 60, 40, -50])  # SO-101: 관절 5개 + 그리퍼
    s5 = np.tile(np.append(q5, 1.0), (48, 1))
    lim5 = ((-110, 110), (-100, 100), (-100, 100), (-100, 100), (-160, 160))
    assert check_chunk(s5, xyz, q5, lim5)[0] == EXEC_ROWS
    s5[3:, 4] = np.radians(158)  # wrist_roll 한계 여유 안쪽
    assert check_chunk(s5, xyz, q5, lim5)[0] == 3
    other = "/dev/serial/by-id/usb-HDSC_CDC_Device_대여-if00"
    assert find_port([other]) == other and find_port([other, PORT]) == PORT
    for bad in ([], [other, other + "2"]):
        try:
            find_port(bad); raise AssertionError("멈췄어야 한다")
        except SystemExit:
            pass
    print("자가 검사 통과")


def open_head_camera():
    """장면 카메라(다이소 USB 카메라)를 이름으로 찾아 연다. 없으면 None: 그 자리는 검은 화면으로 간다."""
    import cv2
    for name in sorted(pathlib.Path("/sys/class/video4linux").glob("video*/name")):
        if "PC CAM" in name.read_text() and (name.parent / "index").read_text().strip() == "0":
            cap = cv2.VideoCapture(f"/dev/{name.parent.name}", cv2.CAP_V4L2)
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # 묵은 화면이 쌓이지 않게
            if cap.read()[0]:
                return cap
            cap.release()
    return None


def head_frame(cap):
    """장면 카메라의 지금 화면. 4:3을 위아래로 잘라 16:9로 만든다(모델은 16:9를 받는다). 실패하면 None."""
    cap.grab()  # 버퍼에 남은 한 장을 버리고 새 화면을 받는다
    ok, img = cap.read()
    if not ok:
        return None
    h, w = img.shape[:2]
    cut = (h - w * 9 // 16) // 2
    return img[cut:h - cut] if cut > 0 else img


def find_port(ports=None):
    """reBot DM의 USB 포트. 우리 팔이 있으면 그것, 없으면(대회장 대여 팔) 하나뿐인 같은 종류 장치. 애매하면 시작하지 않는다."""
    ports = sorted(map(str, pathlib.Path("/dev/serial/by-id").glob("usb-HDSC_CDC_Device_*"))) if ports is None else ports
    if PORT in ports:
        return PORT
    if len(ports) != 1:
        raise SystemExit(f"reBot DM 포트를 못 정했다(찾은 것 {len(ports)}개: {ports}). USB와 전원을 확인하고 한 대만 꽂는다")
    return ports[0]


def sit_check(arm, deg):
    """켜기 전 영점 검사: 앉은 자세에서 관절이 0 근처가 아니면 팔을 닫고 멈춘다."""
    off = {n: round(deg[n], 1) for n in MOTORS if abs(deg[n]) > SIT_TOL_DEG}
    if off or not -5 <= deg["gripper"] <= 25:
        arm.close()
        raise SystemExit(f"앉은 자세 값이 아니다: {off} 그리퍼 {deg['gripper']:.1f}. 팔을 앉히고, 그래도 같으면 영점을 다시 잡는다")


def open_arm():
    """예시 드라이버를 우리 팔에 맞춰 연다: 여러 번 물어 읽기, 우리 그리퍼 범위, 켜기 전 영점 검사.
    can0이 있으면 B601-RS(RobStride, CAN), 없으면 B601-DM(USB 직렬)."""
    spec = importlib.util.spec_from_file_location("seeed_rebot", HERE / "downloads/seeed_rebot/seeed_rebot.py")
    drv = importlib.util.module_from_spec(spec); spec.loader.exec_module(drv)
    if pathlib.Path(f"/sys/class/net/{RS_CHANNEL}").exists():
        return open_rs_arm(drv)
    drv.JAW_DEG["right"] = JAW_DEG
    drv.JAW_TORQUE = GRIP_TORQUE

    class Arm(drv.Arm):
        def __init__(self):
            self._open(find_port(), "right")
            sit_check(self, self._degrees()[0])  # 아직 모터는 하나도 켜지 않았다
            self._switch_on()
            self.dirs = dict(self.dev.config.joint_directions)

        def _states(self):  # 우리 팔은 한 번 물어서는 일부만 답한다
            states = {}
            for _ in range(12):
                for m in self.dev.motors.values():
                    m.request_feedback()
                self.dev.bus.poll_feedback_once()
                states.update({n: m.get_state() for n, m in self.dev.motors.items() if m.get_state() is not None})
                if len(states) == len(self.dev.motors):
                    return states
                time.sleep(0.02)
            silent = sorted(set(self.dev.motors) - set(states))
            raise RuntimeError(f"답하지 않는 모터: {silent} (전원, CAN 선 확인)")

    return Arm()


def open_rs_arm(drv):
    """B601-RS를 연다. Seeed RS 설정은 DM 설정과 관절 방향이 모두 반대라(한계도 거울), 모터 각도 부호를 바꿔
    DM과 같은 값으로 읽고 쓴다. 그래서 HOME_DEG, LIMITS_DEG, 기록한 자세를 그대로 쓴다.
    RobStride는 켜기 전에는 피드백을 안 보내므로, 켜기 전 위치는 파라미터 0x7019(기계 위치)로 읽는다."""
    from lerobot_robot_seeed_b601.config_seeed_b601_dm_follower import SeeedB601DMFollowerConfig
    from lerobot_robot_seeed_b601.config_seeed_b601_rs_follower import SeeedB601RSFollowerConfig
    from lerobot_robot_seeed_b601.seeed_b601_follower import MotorBridgeController, MotorBridgeMode
    from lerobot_robot_seeed_b601.seeed_b601_rs_follower import SeeedB601RSFollower

    if RS_JAW_DEG is None:
        raise SystemExit("RS 그리퍼 범위(RS_JAW_DEG)를 아직 안 쟀다. read_rs.py로 손으로 닫고 벌린 각도를 재서 넣는다")
    cfg = SeeedB601RSFollowerConfig(port=RS_CHANNEL, id="rs_follower")
    dm_dirs = SeeedB601DMFollowerConfig(port="").joint_directions
    assert all(cfg.joint_directions[n] == -dm_dirs[n] for n in dm_dirs), "RS 방향이 DM의 반대가 아니다: 부호 바꾸기를 쓸 수 없다"

    class RsArm(drv.Arm):
        def __init__(self):
            self.side, self.jaw, self.on = "right", RS_JAW_DEG, False
            cfg.joint_limits = {**cfg.joint_limits, "gripper": tuple(sorted(-d for d in self.jaw))}  # RS 부호
            self.dev = SeeedB601RSFollower(cfg)
            self.dev._skip_safe_zero_on_disconnect = True  # disconnect()가 모든 관절을 0으로 몰지 않게
            self.dev.bus = MotorBridgeController(channel=RS_CHANNEL)
            self.dev._add_motors_to_bus()
            self.limits = {n: (-hi, -lo) for n, (lo, hi) in cfg.joint_limits.items()}  # DM 부호
            self.limits["gripper"] = (-200.0, 40.0)  # 빈손으로 닫으면 0도를 15도 넘게 조인다(12-15). 한 바퀴 넘김은 _degrees가 되돌린다
            self.dirs = dict(cfg.joint_directions)
            # 아직 모터는 하나도 켜지 않았다. 그리퍼는 벌린 채 앉혀도 되고 각도도 되돌려 읽으므로 검사에서 뺀다
            sit_check(self, {**self._degrees()[0], "gripper": 0.0})
            self._switch_on()

        def _param_rad(self):
            try:
                return {n: m.robstride_get_param_f32(MECH_POS, timeout_ms=300) for n, m in self.dev.motors.items()}
            except Exception as e:
                raise RuntimeError(f"RS 모터 위치를 못 읽었다({e}). 24V 전원, CAN 선, can0을 확인한다") from e

        def _degrees(self):
            if not self.on:
                deg = {n: -math.degrees(r) for n, r in self._param_rad().items()}
                vel = {n: 0.0 for n in MOTORS}
            else:
                self.dev.bus.poll_feedback_once()
                st = {n: m.get_state() for n, m in self.dev.motors.items()}
                silent = [n for n, s in st.items() if s is None]
                if silent:
                    raise RuntimeError(f"답하지 않는 모터: {silent} (전원, CAN 선 확인)")
                deg = {n: -math.degrees(s.pos) for n, s in st.items()}
                vel = {n: -math.degrees(st[n].vel) for n in MOTORS}
                # 켠 뒤 그리퍼 피드백이 한계 밖으로 읽혔다(12-15, 파라미터는 정상). 그리퍼만 파라미터로 읽는다
                try:
                    deg["gripper"] = -math.degrees(self.dev.motors["gripper"].robstride_get_param_f32(MECH_POS, timeout_ms=100))
                except Exception:  # 도는 중에 가끔 응답이 늦다(12-15): 직전 값을 쓴다
                    deg["gripper"] = getattr(self, "_last_grip_deg", 0.0)
            # 그리퍼를 0도 밑으로 조이면 -8도가 352도로 읽힌다(12-15 실측). 그리퍼는 한 바퀴를 못 돌므로 되돌린다
            g = (deg["gripper"] + 180.0) % 360.0 - 180.0
            if not (math.isfinite(g) and -200.0 <= g <= 40.0):  # 켠 뒤 가끔 이상한 값이 온다(12-15): 직전 값을 쓰고 남긴다
                print(f"[RS] 그리퍼 값 이상 {deg['gripper']!r}, 직전 값을 쓴다", flush=True)
                g = getattr(self, "_last_grip_deg", 0.0)
            deg["gripper"] = self._last_grip_deg = g
            return deg, vel

        def _switch_on(self):
            # 한 모터씩: 끄고 MIT로 바꾼 뒤 켜서 곧바로 지금 자리를 준다. 그리퍼는 힘 없이 둔다(쓸 때 드라이버가 힘을 정한다).
            now = self._param_rad()
            try:
                for n, m in self.dev.motors.items():
                    m.disable(); m.ensure_mode(MotorBridgeMode.MIT); m.enable()
                    if n == "gripper":
                        m.send_mit(0.0, 0.0, 0.0, 1.5, 0.0)
                    else:
                        m.send_mit(now[n], 0.0, cfg.mit_kp[n], cfg.mit_kd[n], 0.0)
                self.on = True
                time.sleep(0.05)
                fb = self._degrees()[0]
                off = {n: round(fb[n] + math.degrees(now[n]), 1) for n in MOTORS if abs(fb[n] + math.degrees(now[n])) > 3}
                if off:
                    raise RuntimeError(f"켠 뒤 피드백 위치가 켜기 전 위치와 다르다(도): {off}")
            except BaseException:
                self.torque_off()
                raise

        def write(self, positions_rad, gripper):
            shut, opened = self.jaw
            deg = {n: -math.degrees(q) for n, q in zip(MOTORS, positions_rad, strict=True)}
            deg["gripper"] = -(shut + gripper * (opened - shut))
            self.dev.send_action({f"{n}.pos": d / self.dirs[n] for n, d in deg.items()})

        def disengage(self):
            self.on = False
            return super().disengage()

    return RsArm()


def move_to(arm, target_rad, grip, deg_s=MOVE_DEG_S, stop=lambda: False):
    """지금 자세에서 target까지 관절 최고 속도 deg_s로 곧게 간다. stop()이 참이 되면 그 자리에서 멈춘다."""
    start, _ = reading(arm)
    target = np.asarray(target_rad, float)
    steps = max(2, math.ceil(np.degrees(np.abs(target - start)).max() / deg_s * SEND_HZ))
    for i in range(1, steps + 1):
        if stop():
            return
        arm.write(start + (target - start) * i / steps, grip)
        time.sleep(1 / SEND_HZ)


def reading(arm):
    r = arm.read()
    return np.asarray(r.positions_rad, float), min(1.0, max(0.0, float(r.gripper)))


def play(arm, q_now, qr, rows, slow, see, stop=lambda: False):
    """묶음의 앞 rows줄을 slow배 느리게, SEND_HZ로 촘촘히 나눠 보낸다. 0.1초마다 see(관절, 그리퍼)로 화면을 넘긴다.
    stop()이 참이 되면 그 자리에서 멈춘다(마지막으로 보낸 자세를 유지)."""
    n = len(q_now)  # reBot 6, SO-101 5. 그 다음 칸이 그리퍼
    path = np.vstack([np.append(q_now, qr[0, n]), qr[:rows, :n + 1]])
    sub = max(1, math.ceil(slow * SEND_HZ / 20))
    seen = time.monotonic()
    for a, b in zip(path[:-1], path[1:]):
        if stop():
            return
        for k in range(1, sub + 1):
            row = a + (b - a) * k / sub
            grip = float(np.clip(row[n], 0, 1))
            arm.write(row[:n], grip)
            if time.monotonic() - seen >= 0.1:  # 움직이는 동안의 화면도 모델에 준다. 상태는 방금 보낸 명령값
                see(row[:n], grip); seen = time.monotonic()
            time.sleep(slow / 20 / sub)


def main():
    import base64
    import cv2
    import pyrealsense2 as rs
    import dream

    prompt = next((a for a in sys.argv[1:] if not a.startswith("--")), PROMPT)  # --로 시작하는 건 옵션이다
    log = open(HERE / "run.log", "a")
    (HERE / "frames").mkdir(exist_ok=True)

    def say(*a):
        line = " ".join(str(x) for x in a)
        print(line); log.write(f"{time.strftime('%H:%M:%S')} {line}\n"); log.flush()

    def jpeg(bgr):
        small = cv2.resize(bgr, (640, 360), interpolation=cv2.INTER_AREA)
        return base64.b64encode(cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 85])[1]).decode()

    say(f"=== 시작. 지시문: {prompt}")
    arm = open_arm()  # 영점 검사를 통과해야 모터가 켜진다
    sit, _ = reading(arm)
    pipe = rs.pipeline(); cfg = rs.config(); cfg.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
    pipe.start(cfg)
    head = None if "--no-head" in sys.argv else open_head_camera()
    say("장면 카메라:", "다이소 카메라" if head is not None else "없음(검은 화면)")
    try:
        say("모터 켬(제자리 유지). 앉은 자세(도):", np.degrees(sit).round(1))
        if input("시작 자세로 올라가고 그리퍼를 벌린다. Enter=진행, q=그만: ").strip() == "q":
            return
        move_to(arm, np.radians(HOME_DEG), 0.0)
        move_to(arm, np.radians(HOME_DEG), 1.0)
        for _ in range(20):  # 그리퍼가 다 벌어질 때까지 기다린다. 덜 벌어진 값을 모델에 주지 않는다
            g0 = reading(arm)[1]; time.sleep(0.3)
            if abs(reading(arm)[1] - g0) < 0.01:
                break
        q, grip = reading(arm)
        say("시작 자세 도착(도):", np.degrees(q).round(1), "그리퍼", round(grip, 2))

        client = dream.DreamClient()

        def open_session():
            client.policy({"checkpoint": "dreamlabs/dream-1-beta", "embodiment": EMB,
                           "ik": {"arm": "seeed_faas", "head": "eef", "solve": "traj"}, "action_hz": 20})
            client.wait_for_ik(60)

        open_session()
        black = jpeg(np.zeros((360, 640, 3), np.uint8))
        n = free = 0  # free: 묻지 않고 이어서 움직일 묶음 수
        fresh = True  # 모델의 화면 창이 비었다: 멈춰 선 채 9장을 채운다

        def see(q_rad, g):
            """지금 손목 화면 한 장과 상태를 모델 창에 넣는다."""
            img = np.asanyarray(pipe.wait_for_frames().get_color_frame().get_data())
            top = head_frame(head) if head is not None else None
            see.top = top if top is not None else see.top
            client.set_observation({"video.head": black if see.top is None else jpeg(see.top), "video.wrist_l": black,
                                    "video.wrist_r": jpeg(img)},
                                   {"state.right_arm": [float(x) for x in q_rad], "state.left_arm": LEFT_REST,
                                    "state.right_grip": [float(g)], "state.left_grip": [1.0], "prompt": prompt})
            return img

        see.top = None  # 장면 카메라의 마지막 화면
        while True:
            q, grip = reading(arm)
            for attempt in range(2):
                try:
                    for _ in range(9 if fresh else 1):
                        img = see(q, grip)
                        if fresh:
                            time.sleep(0.2)
                    fresh = False
                    out = client.get_action(commanded={"q_r_chunk": q.tolist(), "q_l_chunk": LEFT_REST})
                    break
                except dream.DreamError as e:  # 10초 넘게 쉬면 서버가 세션을 끊는다. 새로 열어 한 번 더 묻는다
                    if attempt:
                        raise
                    say("세션이 끊겨 새로 연다:", str(e).splitlines()[0][:80])
                    open_session()
                    fresh = True
            cv2.imwrite(str(HERE / f"frames/{time.strftime('%H%M%S')}_{n:02d}.jpg"), cv2.resize(img, (960, 540)))
            if see.top is not None:
                cv2.imwrite(str(HERE / f"frames/{time.strftime('%H%M%S')}_{n:02d}_top.jpg"), see.top)
            qr, xyz = np.asarray(out["q_r_chunk"], float), np.asarray(out["per_key"]["action.right_eef_xyz"], float)
            try:
                rows, slow, note = check_chunk(qr, xyz, q)
            except ValueError as e:
                say(f"[{n}] 거부: {e}. 움직이지 않는다.")
                free = 0
                if input("Enter=다시 물어보기, q=끝내기: ").strip() == "q":
                    break
                continue
            rows = max(2, min(rows, int(MAX_PLAY_S * 20 / slow)))
            d = (xyz[rows - 1] - xyz[0]) * 100
            say(f"[{n}] 손끝 {xyz[0].round(3)} -> 앞 {d[0]:+.1f} 왼 {d[1]:+.1f} 위 {d[2]:+.1f} cm | 그리퍼 {grip:.2f} -> {qr[rows - 1, 6]:.2f}"
                f" | {rows}줄, {slow:.1f}배 느리게({rows / 20 * slow:.1f}초) {note}")
            if free > 0:
                free -= 1
            else:
                ans = input("Enter=이만큼 움직이기, 숫자=그만큼 묻지 않고 이어서, q=끝내기: ").strip()
                if ans == "q":
                    break
                free = int(ans) - 1 if ans.isdigit() and int(ans) > 0 else 0
            play(arm, q, qr, rows, slow, see)
            n += 1
    except KeyboardInterrupt:
        say("Ctrl+C: 멈춤. 자세를 유지한다.")
        input("앉은 자세로 돌아가려면 Enter (팔 주변을 비우고): ")
    finally:
        pipe.stop()
        if head is not None:
            head.release()
        try:
            q, _ = reading(arm)
            say("앉은 자세로 돌아간다.")
            move_to(arm, np.radians(HOME_DEG), 1.0)  # 책상 위 물체를 피해 시작 자세를 거쳐 내려간다
            move_to(arm, np.zeros(6), 0.0)  # 앉은 자세 = 모터 0도. 시작할 때 읽은 값으로 가면 실행마다 조금씩 밀린다
            time.sleep(1.0)
        finally:
            arm.torque_off()
            say("토크 끔. 끝.")


if __name__ == "__main__":
    selftest() if "--selftest" in sys.argv else main()
