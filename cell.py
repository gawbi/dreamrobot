"""물류 셀: 주문 1건을 끝까지 책임지는 로봇팔. Dream-1이 집고 옮기고, 이 프로그램이 확인하고 멈춘다.

    집기(Dream-1) → 헛손질이면 다시 → 손목을 돌려 태그 스캔(이 프로그램) → 상자에 넣기(Dream-1)
    → 놓는 순간 HALT → 시작 자세 → 위 카메라로 상자 안 확인 → 주문서 체크 → 다음 상품

실행 (사람이 터미널에서. Ctrl+C = 멈추고 앉은 자세로 내려가 모터를 끔):
    .venv/bin/python cell.py --config cell.yaml          실물
    .venv/bin/python cell.py --config cell.yaml --dry    모터를 켜지 않고 카메라·모델만 (손끝 범위 확인용)
    .venv/bin/python cell.py --mock                      전부 모의 (비용 없음)
대시보드: http://127.0.0.1:8091/dash  (--lan 이면 다른 노트북에서 보기만 가능)
자가 검사: .venv/bin/python cell.py --selftest
"""
import argparse
import base64
import http.server
import json
import math
import pathlib
import signal
import threading
import time
import types

import cv2
import numpy as np

import run_dream as rd
from station1 import Judge

HERE = pathlib.Path(__file__).parent
DATA = HERE / "data"
EVENTS = HERE / "experiments/cell.jsonl"
TRIALS = HERE / "experiments/trials_cell.jsonl"  # 시도 한 번에 한 줄: 대시보드 '시험 기록' 표
MAX_EE_CAP = rd.MAX_EE_M_S  # 설정으로 속도 상한을 이보다 올릴 수 없다

# ---------- 팔 프로필 ----------
SO101_JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
PROFILES = {
    "so101": {"ik": "so101_faas", "joints": SO101_JOINTS, "roll": 4,
              # 모터 보정 범위는 드라이버가 따로 막는다. 이건 그 안쪽의 우리 한도
              # 어깨 위아래 아래쪽 -110: 실물 왼팔이 접힌(누운) 자세에서 -103°로 읽힘 (12-14)
              "limits": ((-110, 110), (-110, 100), (-100, 100), (-100, 100), (-160, 160)),
              # shortcut: SO-101 손끝 좌표의 기준점을 아직 실측하지 못했다. --dry 로 범위를 보고 cell.yaml 의 box 로 좁힌다
              "box": ((-0.10, 0.50), (-0.50, 0.50), (-0.03, 0.45))},
    "rebot": {"ik": "seeed_faas", "joints": rd.MOTORS, "roll": 5, "limits": rd.LIMITS_DEG, "box": rd.BOX},
}

DEFAULTS = {
    "arm": "so101", "active": "left", "robot_config": "configs/so101_2arm.yaml",
    "cameras": {"wrist": None, "top": None, "scanner": None}, "head_to_model": True,
    "prompts": {"pick": "pick up the plush toy", "place": "put the plush toy in the cardboard box",
                "exception": "put the plush toy on the table next to the box",
                # 양팔 전달: {to} 는 받는 팔(left/right)로 바뀐다
                "handover": "hand the plush toy to the {to} arm", "relay_place": "put the plush toy in the basket",
                "buffer_place": "put the plush toy on the white tray"},
    "both_arms": False,  # 참이면 집기·넣기에서도 두 팔을 모델이 함께 움직인다 (양팔 전달은 늘 두 팔)
    "order": {"id": "#1024", "items": [{"name": "상품 A", "sku": "SKU-01", "color": "green"},
                                       {"name": "상품 B", "sku": "SKU-02", "color": "red"}]},
    "limits": {"pick_s": 60, "place_s": 45, "retries": 2, "empty_grip": 0.08, "scan_deg": 60, "scan_deg_s": 20,
               "tag_ratio": 0.04, "box_change": 0.03, "handover_s": 45,
               "arm_gap_m": 0.12,       # 두 손끝(모델 좌표)이 이보다 가까워지는 줄부터 자른다
               "handover_gap_m": 0.04},  # 건네기 단계에서는 손끝이 가까워야 하니 따로
    "home_deg": None, "box": None,
}
HSV_DEFAULT = {"green": {"h": 60, "s": 150, "v": 130, "dh": 14, "ds": 90, "dv": 110},
               "red": {"h": 0, "s": 170, "v": 140, "dh": 10, "ds": 85, "dv": 110}}
ROI_DEFAULT = {"scanner": [0.3, 0.25, 0.7, 0.75], "box": [0.6, 0.3, 0.95, 0.9]}  # 화면 비율 (x0, y0, x1, y1)
SKU_COLORS = {"green": (60, 200, 60), "red": (40, 40, 230)}


def load_config(path):
    cfg = json.loads(json.dumps(DEFAULTS))
    if path:
        import yaml
        user = yaml.safe_load(pathlib.Path(path).read_text()) or {}
        for k, v in user.items():
            cfg[k] = {**cfg[k], **v} if isinstance(cfg.get(k), dict) and isinstance(v, dict) else v
    return cfg


def load_json(path, default):
    try:
        return {**default, **json.loads(path.read_text())}
    except (FileNotFoundError, json.JSONDecodeError):
        return json.loads(json.dumps(default))


def load_jsonl_tail(path, n):
    try:
        lines = path.read_text().splitlines()[-n:]
    except FileNotFoundError:
        return []
    out = []
    for line in lines:
        try:
            out.append(json.loads(line))
        except json.JSONDecodeError:
            pass
    return out


# ---------- 색 태그 ----------

def tag_mask(bgr, hsv_spec):
    """HSV 한 색의 마스크. 빨강처럼 0/180 경계를 넘는 색상도 원형 거리로 처리한다."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV).astype(np.int16)
    dh = np.abs(hsv[..., 0] - hsv_spec["h"])
    dh = np.minimum(dh, 180 - dh)
    return ((dh <= hsv_spec["dh"]) & (np.abs(hsv[..., 1] - hsv_spec["s"]) <= hsv_spec["ds"])
            & (np.abs(hsv[..., 2] - hsv_spec["v"]) <= hsv_spec["dv"]))


def crop(img, rect):
    h, w = img.shape[:2]
    x0, y0, x1, y1 = rect
    return img[int(y0 * h):int(y1 * h), int(x0 * w):int(x1 * w)]


def find_tag(bgr, roi, hsv, min_ratio):
    """ROI 안에서 가장 많이 보이는 색 태그 (색 이름, 비율). 없으면 (None, 최대 비율)."""
    part = crop(bgr, roi)
    if part.size == 0:
        return None, 0.0
    best, ratio = None, 0.0
    for name, spec in hsv.items():
        r = float(tag_mask(part, spec).mean())
        if r > ratio:
            best, ratio = name, r
    return (best, ratio) if ratio >= min_ratio else (None, ratio)


def sample_hsv(bgr, x_frac, y_frac):
    """클릭한 점 주변 9x9의 HSV 중앙값으로 색 범위를 만든다 (현장 조명 보정)."""
    h, w = bgr.shape[:2]
    x, y = int(x_frac * w), int(y_frac * h)
    patch = cv2.cvtColor(bgr[max(0, y - 4):y + 5, max(0, x - 4):x + 5], cv2.COLOR_BGR2HSV).reshape(-1, 3)
    hh, ss, vv = np.median(patch, axis=0)
    return {"h": int(hh), "s": int(ss), "v": int(vv), "dh": 10, "ds": 70, "dv": 80}


def box_changed(base_gray, now_bgr, roi, thresh):
    """상자 ROI가 기준 사진보다 달라졌는지 (물체가 들어갔는지). (참거짓, 바뀐 비율)."""
    now = cv2.GaussianBlur(cv2.cvtColor(crop(now_bgr, roi), cv2.COLOR_BGR2GRAY), (7, 7), 0)
    if base_gray is None or base_gray.shape != now.shape:
        return False, 0.0
    frac = float((cv2.absdiff(now, base_gray) > 35).mean())
    return frac >= thresh, frac


def gray_roi(bgr, roi):
    return cv2.GaussianBlur(cv2.cvtColor(crop(bgr, roi), cv2.COLOR_BGR2GRAY), (7, 7), 0)


# ---------- 장치 ----------

class Cameras:
    """카메라마다 읽기 스레드를 돌려 최신 화면만 들고 있는다 (묵은 화면이 쌓이지 않게, 여러 곳에서 동시에 읽게)."""

    def __init__(self, sources):
        self.latest, self.stamp, self.lock, self.stop = {}, {}, threading.Lock(), threading.Event()
        self.readers = {}
        self.alias = {}  # "wrist" → "wrist_right" 처럼: 움직이는 팔을 바꾸면 손목 화면도 따라 바뀐다
        for name, src in sources.items():
            if src is None:
                continue
            self.readers[name] = src
            threading.Thread(target=self._loop, args=(name, src), daemon=True).start()

    def _loop(self, name, src):
        while not self.stop.is_set():
            img = src.read()
            if img is not None:
                with self.lock:
                    self.latest[name], self.stamp[name] = img, time.time()
            time.sleep(0.03)

    def get(self, name):
        name = self.alias.get(name, name)
        with self.lock:
            img = self.latest.get(name)
        return None if img is None else img.copy()

    def age(self):
        return {n: round(time.time() - t, 1) for n, t in self.stamp.items()}

    def close(self):
        self.stop.set()
        time.sleep(0.1)
        for src in self.readers.values():
            src.close()


class UsbCam:
    def __init__(self, path):
        self.cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))  # USB 대역폭을 아낀다
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.read()[0]:
            raise SystemExit(f"카메라가 열리지 않는다: {path} (ls -l /dev/v4l/by-id/)")

    def read(self):
        ok, img = self.cap.read()
        return img if ok else None

    def close(self):
        self.cap.release()


def open_camera(src):
    if src is None:
        return None
    if src == "realsense":
        from station1 import RealSenseCamera
        return RealSenseCamera()
    return UsbCam(src)


class So101Arm:
    """공식 SO-101 드라이버(robots.motor_arm)를 rd.move_to/rd.play가 쓰는 모양(read/write/torque_off)으로 감싼다.
    관절은 URDF 라디안 5개, 그리퍼 0 닫힘 ~ 1 벌림 (Dream 클라이언트가 SO-101 고유 단위로 바꾼다)."""

    def __init__(self, arm_cfg, side, energize):
        self.arm_cfg, self.side = arm_cfg, side
        self._open(energize)

    def _open(self, energize):
        from robots import feetech, motor_arm, so101
        self.fa = motor_arm.open_arm(so101.ARM, self.arm_cfg, self.side, opener=feetech.open_bus, energize=energize)
        self.energized = energize
        self.dof = self.fa.dof

    def power(self, on):
        """켜기: 지금 자세 그대로 힘을 넣는다(버스를 다시 연다). 끄기: 그 자리에서 힘을 뺀다.
        끄기 전에 쉬는 자세로 옮겨 두는 건 부르는 쪽(Cell.power) 몫이다. 브레이크가 없어서 공중에서 끄면 떨어진다."""
        if on == self.energized:
            return
        if on:
            self.fa.close()  # 힘 빠진 팔: 닫아도 힘은 안 들어간다
            self._open(True)
        else:
            self.fa.disengage()
            self.energized = False

    def alarm(self):
        """모터 이상(응답 없음, 과열 등). 없으면 None."""
        if not self.fa.is_alive():
            return self.fa.why_stopped()
        return self.fa.alarm()

    def read(self):
        s = self.fa.read()
        return types.SimpleNamespace(positions_rad=np.asarray(s.positions_rad, float)[:5], gripper=float(s.gripper))

    def write(self, q, grip):
        if not self.energized:
            return  # --dry: 모터를 켜지 않았다
        from robots import types as rt
        pos = np.zeros(self.dof)
        pos[:5] = q
        self.fa.write(rt.ArmCommand(positions_rad=pos, gripper=float(np.clip(grip, 0, 1))))

    def torque_off(self, at_rest=False):
        """at_rest: 이미 우리 쉬는 자세에 내려와 있으면 그 자리에서 힘을 뺀다.
        아니면 드라이버가 패키지 쉬는 자세로 천천히 가서 끈다 (fa.close()는 힘을 남긴 채 닫으니 쓰지 않는다)."""
        if at_rest and self.energized:
            self.fa.disengage()
        self.fa.torque_off()
        self.energized = False


class DryArm:
    """--dry 의 reBot: 읽기만 한다."""

    def __init__(self, inner):
        self.inner = inner

    def read(self):
        return self.inner.read()

    def write(self, q, grip):
        pass

    def torque_off(self):
        self.inner.torque_off()


# ---------- 모의 장치 (팔 없이 전체 흐름 시험) ----------

class MockWorld:
    """모의 세계: 첫 집기는 헛손질, 첫 상품의 태그는 손목을 +30도 넘게 돌려야 보인다, 놓으면 상자에 들어간다."""

    def __init__(self, n, first_empty=True):
        self.n, self.q, self.g = n, np.zeros(n), 1.0
        self.first_empty = first_empty
        self.attempt, self.holding, self.item, self.in_box = 0, False, 0, 0
        self.closed = False
        self.roll0 = None
        self.colors = ["green", "red", "green"]

    def read(self):
        g = self.g
        if self.g < 0.1:  # 닫으라는 명령: 물체가 있으면 그 두께에서 멈춘다
            g = 0.35 if self.holding else 0.02
        return types.SimpleNamespace(positions_rad=self.q.copy(), gripper=g)

    def write(self, q, grip):
        self.q, self.g = np.asarray(q, float).copy(), float(grip)
        if not self.closed and self.g < 0.1:  # 닫는 순간
            self.closed = True
            self.attempt += 1
            self.holding = (self.attempt % 3 != 1) or not self.first_empty  # 첫 시도는 빈손
            self.roll0 = self.q[-1]
        elif self.closed and self.g > 0.2:  # 벌리는 순간 (0.1~0.2는 그대로)
            self.closed = False
            if self.holding:
                self.holding = False
                self.in_box += 1
                self.item += 1

    energized = True  # 모의 팔: 켜기·끄기는 표시만

    def power(self, on):
        self.energized = on

    def alarm(self):
        return None

    def torque_off(self, at_rest=False):
        pass

    def scanner(self):
        img = np.full((480, 640, 3), 90, np.uint8)
        if self._tag_visible():
            cv2.rectangle(img, (260, 180), (380, 300), SKU_COLORS[self.colors[self.item % 3]], -1)
        return img

    def _tag_visible(self):  # 첫 상품은 뒤집혀 있어 손목을 돌려야 보인다
        return self.holding and self.roll0 is not None and (self.item > 0 or np.degrees(self.q[-1] - self.roll0) > 30)

    def top(self):
        img = np.full((480, 640, 3), 150, np.uint8)
        cv2.rectangle(img, (400, 150), (600, 420), (60, 100, 140), 4)
        if self._tag_visible():
            cv2.rectangle(img, (260, 180), (340, 260), SKU_COLORS[self.colors[self.item % 3]], -1)
        for i in range(self.in_box):
            cv2.circle(img, (450 + 50 * i, 300), 30, (0, 220, 255), -1)
        return img


class FnCam:
    def __init__(self, fn):
        self.fn = fn

    def read(self):
        return self.fn()

    def close(self):
        pass


class MockDream:
    """가짜 모델. 지시문으로 단계를 고른다: pick(내려가 닫고 들기), hand(받는 팔이 닫고 → 주는 팔이 벌림), 그 밖(옮겨서 벌리기).
    양팔 상태를 받아 두 팔 묶음을 다 돌려준다. 움직이지 않는 팔은 제자리, 그리퍼 그대로."""

    def __init__(self, active):
        self.active, self.k, self.prompt, self.grips = active, 0, "", {}

    def open(self):
        pass

    def set_observation(self, video, state):
        p = state.get("prompt", "")
        if p != self.prompt:
            self.prompt, self.k = p, 0
        self.grips = {s: state[f"state.{s}_grip"][0] for s in ("left", "right") if f"state.{s}_grip" in state}

    def get_action(self, commanded):
        holder = next((s for s, g in self.grips.items() if g < 0.5), None)  # 쥐고 있는 팔
        t = np.clip(np.arange(48) / (rd.EXEC_ROWS - 1), 0, 1)[:, None]
        k = self.k
        self.k += 1
        out = {"per_key": {}}
        for side in ("left", "right"):
            q = np.asarray(commanded[f"q_{side[0]}_chunk"], float)
            y = 0.12 if side == "right" else -0.12
            g0 = 1.0 if self.grips.get(side, 1.0) > 0.5 else 0.0
            a = b = (0.30, y, 0.15)
            ga = gb = g0
            if "pick" in self.prompt and side != holder:
                a, b, ga, gb = [((0.30, y, 0.15), (0.30, y, 0.03), 1, 1), ((0.30, y, 0.03), (0.30, y, 0.03), 1, 0),
                                ((0.30, y, 0.03), (0.30, y, 0.13), 0, 0)][min(k, 2)]
            elif "hand" in self.prompt and holder:
                if side != holder:  # 받는 팔: 가운데로 와서 닫는다
                    a, b, ga, gb = ((0.30, y, 0.15), (0.30, y / 3, 0.15), 1, 0) if k == 0 else ((0.30, y / 3, 0.15),) * 2 + (0, 0)
                else:  # 주는 팔: 받는 팔이 닫은 다음 묶음에서 벌린다
                    a, b, ga, gb = ((0.30, y, 0.15), (0.30, y / 3, 0.15), 0, 0) if k == 0 else ((0.30, y / 3, 0.15),) * 2 + (0, 1)
            elif "pick" not in self.prompt and "hand" not in self.prompt and side == (holder or self.active):
                a, b, ga, gb = [((0.30, y, 0.13), (0.30, y - 0.2 * np.sign(y), 0.14), 0, 0),
                                ((0.30, y - 0.2 * np.sign(y), 0.14),) * 2 + (0, 1)][min(k, 1)]
            xyz = np.asarray(a) + (np.asarray(b) - np.asarray(a)) * t
            out[f"q_{side[0]}_chunk"] = np.hstack([np.tile(q, (48, 1)), ga + (gb - ga) * t]).tolist()
            out["per_key"][f"action.{side}_eef_xyz"] = xyz.tolist()
        return out


class RealDream:
    """양팔 embodiment로 세션을 연다. 쉬는 팔은 접힌 자세로만 보이고 명령은 받지 않는다."""

    def __init__(self, ik):
        import dream
        self.errors, self.c, self.ik = dream.DreamError, dream.DreamClient(), ik

    def open(self):
        self.c.policy({"checkpoint": "dreamlabs/dream-1-beta", "embodiment": rd.EMB,
                       "ik": {"arm": self.ik, "head": "eef", "solve": "traj"}, "action_hz": 20})
        self.c.wait_for_ik(90)

    def set_observation(self, video, state):
        self.c.set_observation(video, state)

    def get_action(self, commanded):
        return self.c.get_action(commanded=commanded)


# ---------- 셀 ----------

class Halt(Exception):
    """사람이 멈췄다."""


class ArmPoints:
    """두 팔 몸통 거리 검사용: 관절값 → 손목·그리퍼·손끝 점들 (Dream IK의 URDF, 두 팔 공통 좌표).
    손끝 점 하나만 보면 그리퍼 몸통이 다른 팔 손목에 닿는 걸 못 본다(12-14 건네기에서 실제로 닿음)."""

    def __init__(self, ik):
        import yourdfpy
        from dream_ik import specs
        arms = next(v[ik] for k in dir(specs) for v in [getattr(specs, k)] if isinstance(v, dict) and isinstance(v.get(ik), dict))
        self.sp = arms
        self.urdf = {s: yourdfpy.URDF.load(str(arms[s].urdf)) for s in ("left", "right")}

    def points(self, side, q):
        """q: 관절 라디안 n개 → (k, 3) 손목, 손목~그리퍼 가운데, 그리퍼, 그리퍼~손끝 가운데, 손끝."""
        sp, u = self.sp[side], self.urdf[side]
        u.update_cfg(dict(zip(sp.joints, list(q) + [0.0] * (len(sp.joints) - len(q)))))
        w = u.get_transform("wrist_link")[:3, 3]
        T = u.get_transform(sp.flange)
        f, tip = T[:3, 3], T[:3, :3] @ np.asarray(sp.tools["tcp"].offset) + T[:3, 3]
        return np.array([w, (w + f) / 2, f, (f + tip) / 2, tip])

    def min_gap(self, ql, qr):
        """두 팔 점들 사이 가장 가까운 거리(m)."""
        a, b = self.points("left", ql), self.points("right", qr)
        return float(np.linalg.norm(a[:, None] - b[None], axis=2).min())


class Cell:
    def __init__(self, cfg, arm, masked_q, cams, dream_client, say=print, mock_world=None):
        self.cfg, self.arm, self.cams, self.dream, self.say = cfg, arm, cams, dream_client, say
        self.prof = PROFILES[cfg["arm"]]
        self.n = len(self.prof["joints"])
        self.active = cfg["active"]
        self.masked = "right" if self.active == "left" else "left"
        self.masked_q = list(masked_q)
        self.box = tuple(map(tuple, cfg["box"])) if cfg.get("box") else self.prof["box"]
        self.lim = cfg["limits"]
        self.points = None  # ArmPoints: 실물 SO-101 두 팔일 때 main 에서 넣는다
        self.home_rad = np.radians(cfg["home_deg"]) if cfg.get("home_deg") else None
        self.hsv = load_json(DATA / "hsv.json", HSV_DEFAULT)
        self.rois = load_json(DATA / "rois.json", ROI_DEFAULT)
        self._load_poses()
        if self.home_rad is None and "home" in self.poses:
            self.home_rad = np.radians(self.poses["home"])
        self.rests = {}  # 팔별 켰을 때 자세 (관절 라디안, 그리퍼) = 저장한 rest가 없을 때의 쉬는 자세
        self.other = None  # 쉬는 팔 (SO-101 양팔). 모터 켜기·팔 바꾸기에 쓴다
        self.dry = False  # --dry: 모터를 켜지 못한다
        self.last_plan, self.trials = None, load_jsonl_tail(TRIALS, 20)
        self.settings_path = None
        self.world = mock_world
        self.stop_flag = threading.Event()
        self.lock = threading.Lock()
        self.thread = None
        self.state, self.detail, self.banner = "대기", "", ""
        self.order = self._new_order(cfg["order"])
        self.log_lines, self.session_open, self.last_tag = [], False, (None, 0.0)
        self.box_base = None
        self.stats = {"chunks": 0, "refused": 0, "empty_grasps": 0, "scans": 0, "trimmed": 0}
        self.grip_cmd = 1.0
        self.grip_cmds = {}  # 팔별 마지막 그리퍼 명령
        self.holder = None  # 지금 물건을 쥔 팔
        self.judges = {}
        self.homes = {}  # 저장한 시작 자세가 없는 팔: 처음 부를 때의 자세

    # --- 공통 ---
    def note(self, *parts, event=None):
        line = " ".join(str(p) for p in parts)
        self.say(line)
        self.log_lines = (self.log_lines + [f"{time.strftime('%H:%M:%S')} {line}"])[-12:]
        EVENTS.parent.mkdir(parents=True, exist_ok=True)
        with EVENTS.open("a") as f:
            f.write(json.dumps({"t": time.time(), "state": self.state, "msg": line, **(event or {})}, ensure_ascii=False) + "\n")

    def set_state(self, state, detail=""):
        self.state, self.detail = state, detail
        self.note(f"[{state}] {detail}")

    def _poses_file(self):
        return DATA / f"poses_{self.cfg['arm']}_{self.active}.json"

    def _load_poses(self):
        """팔마다 따로 저장한 자세(도): home, scan, rest. 예전 공용 파일(poses_<arm>.json)이 있으면 그걸 쓴다."""
        f = self._poses_file()
        self.poses = load_json(f if f.exists() else DATA / f"poses_{self.cfg['arm']}.json", {})

    def running(self):
        return self.thread is not None and self.thread.is_alive()

    def _powered(self, arm):
        return bool(getattr(arm, "energized", True))  # reBot 등 켜기·끄기가 없는 팔은 늘 켜져 있다고 본다

    def _new_order(self, spec):
        return {"id": spec["id"], "items": [{**it, "status": "대기"} for it in spec["items"]], "complete": False}

    def reading(self):
        r = self.arm.read()
        return np.asarray(r.positions_rad, float)[:self.n], float(np.clip(r.gripper, 0, 1))

    def check(self):
        if self.stop_flag.is_set():
            raise Halt()

    def status(self):
        q, g = self.reading()
        return {"server": "cell", "arm": self.cfg["arm"], "arms": 2, "active": self.active, "state": self.state,
                "detail": self.detail, "banner": self.banner, "order": self.order, "joints_deg": np.degrees(q).round(1).tolist(),
                "grip": round(g, 2), "tag": {"color": self.last_tag[0], "ratio": round(self.last_tag[1], 3)},
                "stats": self.stats, "log": self.log_lines, "poses": self.poses, "cameras": self.cams.age(), "scan_roi": self.rois["scanner"],
                "running": self.running(), "dry": self.dry,
                "power": {"active": self._powered(self.arm), "other": None if self.other is None else self._powered(self.other)},
                "alarm": getattr(self.arm, "alarm", lambda: None)(), "two_arms": self.other is not None,
                "joint_names": list(self.prof["joints"]), "limits_deg": [list(v) for v in self.prof["limits"]],
                "other": self._other_status(), "holder": self.holder, "moving": self.moving_sides(),
                "settings": self.settings(), "plan": self.last_plan, "trials": self.trials[-10:]}

    def _other_status(self):
        if self.other is None:
            return None
        try:
            q, g = self.read_side(self.masked)
            return {"side": self.masked, "joints_deg": np.degrees(q).round(1).tolist(), "grip": round(g, 2),
                    "alarm": getattr(self.other, "alarm", lambda: None)()}
        except Exception as e:  # 쉬는 팔이 응답하지 않아도 상태 화면은 떠야 한다
            return {"side": self.masked, "error": str(e)[:100]}

    # --- 팔 ---
    def arm_of(self, side):
        return self.arm if side == self.active else self.other

    def read_side(self, side):
        r = self.arm_of(side).read()
        return np.asarray(r.positions_rad, float)[:self.n], float(np.clip(r.gripper, 0, 1))

    def moving_sides(self, both=None):
        """이번 단계에서 모델이 움직이는 팔. 양팔이면 [left, right], 아니면 [움직이는 팔]."""
        both = self.cfg.get("both_arms") if both is None else both
        return ["left", "right"] if (both and self.other is not None) else [self.active]

    def poses_for(self, side):
        if side == self.active:
            return self.poses
        return load_json(DATA / f"poses_{self.cfg['arm']}_{side}.json", {})

    def home_of(self, side):
        """시작 자세(라디안). 저장한 게 없으면 처음 부를 때의 자세를 시작 자세로 기억한다."""
        if side == self.active and self.home_rad is not None:
            return self.home_rad
        p = self.poses_for(side)
        if "home" in p:
            return np.radians(p["home"])
        if side not in self.homes:
            self.homes[side] = self.read_side(side)[0]
        if side == self.active:
            self.home_rad = self.homes[side]
        return self.homes[side]

    # --- 움직임 ---
    def _go(self, arm, target, grip):
        """move_to 를 하되, 도는 중에 정지를 누르면 이동 도중이라도 그 자리에서 멈춘다."""
        running = self.running()  # 시작 자세·쉬는 자세 버튼은 스레드 밖에서 부른다: 지난번 정지 표시에 걸리지 않게
        rd.move_to(arm, target, grip, stop=self.stop_flag.is_set if running else lambda: False)
        if running:
            self.check()

    def go_home(self, sides=None):
        """팔마다 차례로 시작 자세로 (동시에 움직이면 서로 걸릴 수 있다). 그리퍼는 벌린다."""
        for side in sides or [self.active]:
            arm = self.arm_of(side)
            target = self.home_of(side)
            self._go(arm, target, self.read_side(side)[1])
            self._go(arm, target, 1.0)
            self.grip_cmds[side] = 1.0
        self.grip_cmd = 1.0
        time.sleep(0.0 if self.world else 0.8)

    def _observe(self, states, prompt):
        """states: 움직이는 팔 {side: (관절, 그리퍼)}. 움직이지 않는 팔은 접힌 자세로 보인다.
        손목 화면은 팔마다 카메라가 있으면 진짜를 넣는다 (쉬는 팔 것도: 모델은 세 화면을 같이 보도록 학습됐다)."""
        def enc(img):
            small = cv2.resize(img, (640, 360), interpolation=cv2.INTER_AREA)
            return base64.b64encode(cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 85])[1]).decode()

        black = enc(np.zeros((360, 640, 3), np.uint8))
        top = self.cams.get("top")
        video = {"video.head": enc(top) if (top is not None and self.cfg["head_to_model"]) else black}
        state = {"prompt": prompt}
        for side in ("left", "right"):
            img = self.cams.get(f"wrist_{side}") if f"wrist_{side}" in self.cams.readers else (
                self.cams.get("wrist") if side == self.active else None)
            video[f"video.wrist_{side[0]}"] = enc(img) if img is not None else black
            if side in states:
                q, g = states[side]
                state[f"state.{side}_arm"], state[f"state.{side}_grip"] = [float(x) for x in q], [float(g)]
            else:
                q, g = self._still(side)
                state[f"state.{side}_arm"], state[f"state.{side}_grip"] = q, [g]
        self.dream.set_observation(video, state)

    def _still(self, side):
        """움직이지 않는 팔의 상태: 실제 팔이 붙어 있으면 지금 읽은 값(왼팔이 집는 동안 오른팔도 쉬는 팔이 된다)."""
        if self.other is None:
            return self.masked_q, 1.0
        q, g = self.read_side(side)
        return [float(x) for x in q], float(g)

    def _ask(self, states, prompt, fresh):
        """세션을 (필요하면) 열고 관측을 넣은 뒤 묶음 하나를 받는다: {side: (관절+그리퍼 [48, n+1], 손끝 xyz [48, 3])}.
        fresh(새 지시문·새 세션)면 관측을 여러 번 넣어 모델이 화면을 따라잡게 한다."""
        commanded = {f"q_{s[0]}_chunk": (states[s][0].tolist() if s in states else self._still(s)[0]) for s in ("left", "right")}
        for attempt in range(2):
            try:
                if not self.session_open:
                    self.dream.open()
                    self.session_open, fresh = True, True
                for _ in range(9 if fresh else 1):
                    self._observe(states, prompt)
                    if fresh and not self.world:
                        time.sleep(0.2)
                out = self.dream.get_action(commanded)
                return {s: (np.asarray(out[f"q_{s[0]}_chunk"], float), np.asarray(out["per_key"][f"action.{s}_eef_xyz"], float))
                        for s in states}
            except getattr(self.dream, "errors", ()) as e:  # 10초 넘게 쉬면(스캔 중 등) 세션이 끊긴다
                if attempt:
                    raise
                self.note("세션을 새로 연다:", str(e).splitlines()[0][:80])
                self.session_open = False

    def _check_plans(self, states, plans, gap):
        """팔마다 rd.check_chunk (관절 한도·손끝 상자·속도) → 가장 짧은 줄 수, 가장 느린 배수.
        두 팔이면 두 손끝 거리(모델 좌표)가 gap보다 가까워지는 줄부터 자른다. 실행하면 안 되면 ValueError."""
        rows, slow, notes = rd.EXEC_ROWS, 1.0, []
        for side, (qr, xyz) in plans.items():
            try:
                r, sl, note = rd.check_chunk(qr, xyz, states[side][0], self.prof["limits"], self.box, self.prof["joints"])
            except ValueError as e:
                raise ValueError(f"{side}: {e}")
            rows, slow = min(rows, r), max(slow, sl)
            if note:
                notes.append(f"{side}: {note}")
        if len(plans) == 2 and gap:
            if self.points is not None:  # 실물 SO-101: 손끝만이 아니라 손목·그리퍼 몸통까지
                d = np.array([self.points.min_gap(plans["left"][0][i, :self.n], plans["right"][0][i, :self.n])
                              for i in range(rows)])
            else:
                d = np.linalg.norm(plans["left"][1][:rows] - plans["right"][1][:rows], axis=1)
            # 하한보다 가까우면서 첫 줄(지금)보다 1cm 넘게 더 다가가는 줄만 막는다: 건넨 직후처럼 이미 붙어 있으면 멀어지는 건 된다
            close = np.flatnonzero((d < gap) & (d < d[0] - 0.01)) if d[0] < gap else np.flatnonzero(d < gap)
            if close.size:
                rows = int(close[0])
                notes.append(f"두 팔이 {d[close[0]] * 100:.0f}cm까지 가까워져 {rows}줄까지만")
                if rows < 2:
                    raise ValueError(f"두 팔이 {d.min() * 100:.0f}cm까지 가까워진다 (하한 {gap * 100:.0f}cm)")
        return rows, slow, "; ".join(notes)

    def _play(self, states, plans, rows, slow, prompt):
        """모든 팔을 같은 박자로: rd.play처럼 묶음의 앞 rows줄을 slow배 느리게, SEND_HZ로 촘촘히. 멈춤이면 그 자리에서."""
        paths = {s: np.vstack([np.append(states[s][0], qr[0, self.n]), qr[:rows, :self.n + 1]]) for s, (qr, _) in plans.items()}
        sub = max(1, math.ceil(slow * rd.SEND_HZ / 20))
        seen = time.monotonic()
        for i in range(rows):
            if self.stop_flag.is_set():
                return
            for k in range(1, sub + 1):
                now = {}
                for s, path in paths.items():
                    row = path[i] + (path[i + 1] - path[i]) * k / sub
                    g = float(np.clip(row[self.n], 0, 1))
                    self.arm_of(s).write(row[:self.n], g)
                    now[s] = (row[:self.n], g)
                if time.monotonic() - seen >= 0.1:  # 움직이는 동안의 화면도 모델에 준다. 상태는 방금 보낸 명령값
                    self._observe(now, prompt)
                    seen = time.monotonic()
                time.sleep(slow / 20 / sub)

    def dream_phase(self, prompt, seconds, until, sides=None, judges=None, gap=None):
        """Dream-1에 지시문을 주고 묶음마다 검사 → 실행 → until(judges, released) 판정을 반복한다.
        until이 돌려준 값으로 끝난다. judges(팔별 Judge)를 넘기면 이어서 판정한다."""
        sides = sides or [self.active]
        judges = judges if judges is not None else {}
        for s in sides:
            judges.setdefault(s, Judge())
        self.judges = judges
        gap = self.lim["arm_gap_m"] if gap is None else gap
        t0, fresh, refused = time.monotonic(), True, 0
        while True:
            self.check()
            if time.monotonic() - t0 > seconds:
                return "시간 초과"
            states = {s: self.read_side(s) for s in sides}
            plans = self._ask(states, prompt, fresh)
            fresh = False
            try:
                rows, slow, cut = self._check_plans(states, plans, gap)
            except ValueError as e:
                refused += 1
                self.stats["refused"] += 1
                self.note("묶음 거부:", e)
                if refused >= 3:
                    return f"묶음 거부 3회: {e}"
                continue
            refused = 0
            self.stats["trimmed"] += bool(cut)
            rows = max(2, min(rows, int(rd.MAX_PLAY_S * 20 / slow)))
            self._play(states, plans, rows, slow, prompt)
            for s, (qr, _) in plans.items():
                self.grip_cmds[s] = float(np.clip(qr[rows - 1, self.n], 0, 1))
            self.grip_cmd = self.grip_cmds.get(self.active, self.grip_cmd)
            self.stats["chunks"] += 1
            self.check()
            released = {s: judges[s].update(xyz[:rows], qr[:rows, self.n]) for s, (qr, xyz) in plans.items()}
            end = until(judges, released)
            if end:
                return end

    def pick(self, sides=None):
        """집기. 어느 팔이든 닫고 들면 '잡음' (그 팔이 self.holder). 헛손질(끝까지 닫힘)이면 그 팔을 벌리고 다시."""
        sides = sides or self.moving_sides()
        for attempt in range(self.lim["retries"] + 1):
            self.set_state("집기", f"Dream-1 · 시도 {attempt + 1}" + (" · 양팔" if len(sides) == 2 else ""))
            empty = []

            def until(judges, released):
                closed = [s for s, j in judges.items() if j.closed]
                if not closed:
                    return None
                time.sleep(0.0 if self.world else 0.3)  # 그리퍼가 멈출 때까지
                for s in closed:
                    g = self.read_side(s)[1]
                    if g <= self.lim["empty_grip"]:
                        empty.append((s, g))
                        return "헛손질"
                    if judges[s].lifted:
                        self.holder = s
                        return "잡음"
                return None

            end = self.dream_phase(self.cfg["prompts"]["pick"], self.lim["pick_s"], until, sides)
            if end == "잡음":
                self.note(f"잡음: {self.holder} 팔")
                return True
            if end == "헛손질":
                self.stats["empty_grasps"] += 1
                self.banner = "헛손질 감지 → 다시 집기"
                side, g = empty[0]
                self.note(f"헛손질: {side} 그리퍼가 {g:.3f}까지 닫혔다(기준 {self.lim['empty_grip']}). 벌리고 다시 집는다",
                          event={"kind": "empty_grasp", "grip": round(float(g), 3)})
                q, _ = self.read_side(side)
                rd.move_to(self.arm_of(side), q, 1.0)
                self.grip_cmds[side] = 1.0
                time.sleep(0.0 if self.world else 0.8)
                continue
            self.note("집기 실패:", end)
        return False

    def handover(self):
        """쥔 팔(self.holder)이 다른 팔에 건넨다. 받는 팔이 닫았고(빈손 아님) 주는 팔이 벌리면 '건넴', holder가 바뀐다."""
        giver = self.holder
        taker = "left" if giver == "right" else "right"
        prompt = self.cfg["prompts"]["handover"].replace("{to}", taker)
        self.set_state("건네기", f"{giver} → {taker} · {prompt}")

        def until(judges, released):
            if not judges[taker].closed:
                return None
            time.sleep(0.0 if self.world else 0.3)
            if self.read_side(taker)[1] <= self.lim["empty_grip"]:
                return None  # 받는 팔이 빈손으로 닫았다: 모델이 다시 벌리고 잡게 둔다
            if self.grip_cmds.get(giver, 0.0) > Judge.OPEN:
                self.holder = taker
                return "건넴"
            return None

        return self.dream_phase(prompt, self.lim["handover_s"], until, ["left", "right"], {"left": Judge(), "right": Judge()},
                                gap=self.lim["handover_gap_m"])

    def _look(self):
        """스캐너 영역에 지금 보이는 색종이 색 또는 None."""
        img = self.cams.get("scanner")
        self.last_tag = find_tag(img, self.rois["scanner"], self.hsv, self.lim["tag_ratio"]) if img is not None else (None, 0.0)
        return self.last_tag[0]

    def scan(self):
        """Dream-1을 쉬게 하고 쥔 팔의 손목을 돌려 스캐너 카메라(따로 없으면 위 카메라)에 태그를 보여 준다. 찾은 색 또는 None."""
        self.set_state("스캔", "태그 찾는 중")
        self.stats["scans"] += 1
        side = self.holder or self.active
        arm = self.arm_of(side)
        grip = self.grip_cmds.get(side, self.grip_cmd)
        look = self._look

        if "scan" in self.poses_for(side):  # Dream-1이 들어 올린 자리는 매번 다르다: 스캐너 앞 정해 둔 자세로 옮긴 뒤 본다
            self._go(arm, np.radians(self.poses_for(side)["scan"]), grip)
        time.sleep(0.0 if self.world else 0.5)
        if look():
            return self.last_tag[0]
        q0, _ = self.read_side(side)
        r = self.prof["roll"]
        lo, hi = (np.radians(v) for v in self.prof["limits"][r])
        step = np.radians(self.lim["scan_deg_s"]) / rd.SEND_HZ
        self.banner = "태그가 안 보인다 → 손목 회전 스캔"
        for target_deg in (self.lim["scan_deg"], -self.lim["scan_deg"], 0):
            target = float(np.clip(q0[r] + np.radians(target_deg), lo + np.radians(rd.MARGIN_DEG), hi - np.radians(rd.MARGIN_DEG)))
            q = self.read_side(side)[0]
            while abs(target - q[r]) > step / 2:
                self.check()
                q[r] += np.sign(target - q[r]) * min(step, abs(target - q[r]))
                arm.write(q, grip)  # 그리퍼는 쥔 그대로
                time.sleep(1 / rd.SEND_HZ)
                if int(time.monotonic() * 10) % 2 == 0 and look():  # 0.2초마다 본다
                    self.note(f"태그 발견: 손목 {np.degrees(q[r] - q0[r]):+.0f}도")
                    return self.last_tag[0]
        return look()

    def _verify(self, color, scanned):
        """색에 맞는 대기 상품을 '확인됨'으로. scanned: 실제로 읽었는지 (검수를 건너뛴 상품은 화면에 정보 카드를 띄우지 않는다)."""
        item = next((it for it in self.order["items"] if it["color"] == color and it["status"] == "대기"), None)
        if item:
            item["status"], item["scanned"] = "확인됨", scanned
            self.banner = f"{item['sku']} 확인 ✓"
            self.note(f"{item['name']} {item['sku']} 확인", event={"kind": "verified", "sku": item["sku"]})
        return item

    def place(self, prompt, sides=None):
        """쥔 팔(self.holder)이 놓으면 '놓음' → HALT. 판정은 집기·건네기에서 이어받은 self.judges."""
        sides = sides or self.moving_sides()
        holder = self.holder or self.active
        self.set_state("넣기", prompt)

        def until(judges, released):
            return "놓음" if released.get(holder) else None

        end = self.dream_phase(prompt, self.lim["place_s"], until, sides, judges=self.judges)
        if end == "놓음":
            self.banner = "투하 감지 → HALT"
            self.set_state("HALT", "놓는 순간 Dream-1 호출 중단")
        return end

    def run_order(self, relay=False):
        """주문 전체: 상품마다 집기 → 스캔(검수) → 넣기 → 상자 확인. 결과 문자열을 돌려준다.
        relay: 3막 양팔 버전. 집기(움직이는 팔 혼자) → 스캔 → 다른 팔에 건네기 → 받은 팔이 넣기.
        검수에 실패한 물건(UNVERIFIED)은 건네지 않고 쥔 팔이 바로 예외 구역에 둔다."""
        sides = ["left", "right"] if relay else self.moving_sides()
        self.set_state("시작", f"주문 {self.order['id']}" + (" · 양팔 전달" if relay else ""))
        self.holder = None
        self.go_home(sides)
        if self.other is not None:  # 쉬는 팔은 방금 시작 자세로 왔다: 모델에 보낼 자세를 지금 값으로
            self.masked_q = [float(x) for x in self.other.read().positions_rad]
        top = self.cams.get("top")
        self.box_base = gray_roi(top, self.rois["box"]) if top is not None else None
        while not self.order["complete"]:
            # 실물(12-14): 두 팔로 집게 하면 모델이 두 팔 다 집으러 가서 헛손질한다. 집기는 한 팔만.
            if not self.pick([self.active] if relay else sides):
                self.set_state("실패", "집기 실패. 물건 위치를 바꿔 다시 시작")
                return "집기 실패"
            if self.cams.alias.get("scanner", "scanner") in self.cams.readers:
                color = self.scan()
                item = self._verify(color, True)
            else:  # 스캐너 카메라가 없으면 검수를 건너뛴다 (화면·기록에 그렇게 남긴다)
                color = next((it["color"] for it in self.order["items"] if it["status"] == "대기"), None)
                self.note("스캐너 카메라 없음: 검수를 건너뛰고 다음 상품으로 본다", event={"kind": "scan_skipped"})
                item = self._verify(color, False)
            if item:
                if relay:
                    giver = self.holder
                    end = self.handover()
                    if end != "건넴":
                        item["status"] = "대기"
                        self.set_state("실패", f"건네기 실패: {end}")
                        return f"건네기 실패: {end}"
                    self.banner = f"{item['sku']} 건넴 ✓ {giver} → {self.holder}"
                    self.note(f"건넴: 이제 {self.holder} 팔이 쥐고 있다", event={"kind": "handover", "to": self.holder})
                    self.judges = {self.holder: self._holding_judge()}
                    end = self.place(self.cfg["prompts"]["relay_place"], sides)
                else:
                    end = self.place(self.cfg["prompts"]["place"], sides)
            else:
                why = "태그 없음" if color is None else f"주문에 없는 상품({color})"
                self.banner = f"UNVERIFIED: {why} → 예외 구역"
                self.note("UNVERIFIED:", why, event={"kind": "unverified", "color": color})
                end = self.place(self.cfg["prompts"]["exception"], sides)
            self.go_home(sides)
            top = self.cams.get("top")
            if item:
                if top is not None:
                    changed, frac = box_changed(self.box_base, top, self.rois["box"], self.lim["box_change"])
                    item["status"] = "담음" if (changed and end == "놓음") else "확인 필요"
                    self.note(f"상자 확인: 바뀐 비율 {frac:.3f} → {item['status']}", event={"kind": "box_check", "frac": frac})
                    if changed:
                        self.box_base = gray_roi(top, self.rois["box"])
                else:  # 위 카메라가 없으면 '놓음' 판정만으로 담음 (사람이 눈으로 확인)
                    item["status"] = "담음" if end == "놓음" else "확인 필요"
                    self.note(f"위 카메라 없음: 놓음 판정만으로 {item['status']}", event={"kind": "box_check", "frac": None})
                if item["status"] != "담음":
                    self.set_state("확인 필요", "상자에 들어갔는지 사람이 확인")
                    return "확인 필요"
            self.holder = None
            self.order["complete"] = all(it["status"] == "담음" for it in self.order["items"])
        self.banner = f"ORDER COMPLETE {self.order['id']}"
        self.set_state("주문 완료", self.order["id"])
        return "주문 완료"

    def run_pick(self):
        """집기만: 시작 자세 → 집기. 들고 있으면 그 자세로 멈춘다 (다음은 '넣기만')."""
        self.set_state("시작", "집기만")
        self.holder = None
        self.go_home(self.moving_sides())
        if self.pick():
            self.set_state("집기 끝", "잡고 들었다. 다음은 '넣기만'")
            return "잡음"
        self.set_state("실패", "집기 실패. 물건 위치를 바꿔 다시")
        return "집기 실패"

    def run_watch(self):
        """구역 감시: 사람이 스캔 구역에 물건을 놓으면 확인(화면에서 삑), 치우면 다음을 기다린다. 팔은 쓰지 않는다. 정지로 끝낸다."""
        self.set_state("스캔 대기", "스캔 구역에 물건을 놓으면 확인한다")
        shown, last, same = None, None, 0
        while True:
            self.check()
            color = self._look()
            same = same + 1 if color == last else 1
            last = color
            if same == 4 and color != shown:  # 0.4초 이어서 같은 색일 때만: 지나가는 손이나 흔들림에 울리지 않게
                shown, self.banner = color, ""
                self.order = self._new_order(self.cfg["order"])
                if color and not self._verify(color, True):
                    self.banner = f"UNVERIFIED: 주문에 없는 상품({color})"
                    self.note(self.banner, event={"kind": "unverified", "color": color})
            time.sleep(0.1)

    def run_scan_ready(self):
        """스캔만 시험 1: 스캔 자세로 가서 그리퍼를 벌리고 기다린다. 사람이 물건을 물려 준다."""
        side = self.active
        if "scan" not in self.poses_for(side):
            raise RuntimeError("스캔 자세가 없다. 대시보드에서 먼저 저장")
        self.set_state("시작", "스캔 자세로")
        self.holder = None
        self.go_home([side])
        self._go(self.arm_of(side), np.radians(self.poses_for(side)["scan"]), 1.0)
        self.set_state("스캔 준비", "그리퍼 사이에 물건을 넣고 '스캔만'을 누른다")
        return "준비"

    def run_scan(self):
        """스캔만 시험 2: 그리퍼를 2초에 걸쳐 닫아 쥐고, 손목을 돌려 색종이를 찾는다. Dream-1은 부르지 않는다."""
        side = self.active
        arm = self.arm_of(side)
        self.set_state("스캔", "그리퍼 닫는 중")
        q, g0 = self.read_side(side)
        for g in np.linspace(g0, 0.0, 2 * rd.SEND_HZ):
            self.check()
            arm.write(q, float(g))
            time.sleep(1 / rd.SEND_HZ)
        self.grip_cmds[side] = self.grip_cmd = 0.0
        time.sleep(0.0 if self.world else 0.5)
        g = self.read_side(side)[1]
        if g <= self.lim["empty_grip"]:
            self.set_state("실패", f"빈손이다(그리퍼 {g:.3f})")
            return "빈손"
        self.holder = side
        color = self.scan()
        if self._verify(color, True):
            self.set_state("스캔 끝", "확인됨. 쥔 채로 멈춤")
            return f"확인: {color}"
        why = "색종이가 안 보인다" if color is None else f"주문에 없는 상품({color})"
        self.banner = f"UNVERIFIED: {why}"
        self.note(self.banner, event={"kind": "unverified", "color": color})
        self.set_state("스캔 끝", why)
        return why

    def run_place(self):
        """넣기만: 지금 쥐고 있는 물건을 넣는다. 이미 잡고 든 상태로 보고, 그리퍼를 벌리면 '놓음'."""
        self.set_state("시작", "넣기만")
        self.holder = self._holding_side()
        self.judges = {self.holder: self._holding_judge()}
        end = self.place(self.cfg["prompts"]["place"]) or "?"
        if end != "놓음":
            self.set_state("넣기 끝", end)
        return end

    def _holding_side(self):
        """지금 무언가 쥔 팔: 집기에서 정한 holder, 없으면 그리퍼가 덜 닫힌(물체가 낀) 팔, 그것도 없으면 움직이는 팔."""
        if self.holder:
            return self.holder
        for side in self.moving_sides():
            g = self.read_side(side)[1]
            if self.lim["empty_grip"] < g < 0.5:
                return side
        return self.active

    @staticmethod
    def _holding_judge():
        """이미 잡고 든 상태로 보는 판정: 그리퍼를 벌리면 '놓음'."""
        judge = Judge()
        judge.closed = judge.lifted = True
        judge.grasp = np.full(3, np.inf)  # 잡은 자리를 모른다: 옮긴 거리 조건이 늘 참이 되게
        return judge

    def run_buffer(self):
        """3막 전달대 버전: 움직이는 팔이 집어 가운데 전달대에 놓고 → 빠진 뒤 → 다른 팔이 전달대에서 집어 상자에 넣는다.
        공중 건네기(run_relay)는 실물에서 시간 초과·떨어뜨림이 나서(12-14) 한 번에 한 팔만 움직이게 나눴다."""
        if self.other is None:
            raise RuntimeError("전달대 경유는 팔 두 개가 필요하다")
        a, b = self.active, self.masked
        p = self.cfg["prompts"]
        self.set_state("시작", f"주문 {self.order['id']} · 전달대 경유")
        self.holder = None
        self.go_home([b, a])
        top = self.cams.get("top")
        self.box_base = gray_roi(top, self.rois["box"]) if top is not None else None
        item = next((it for it in self.order["items"] if it["status"] == "대기"), None)
        if item is None:
            return "주문에 남은 상품 없음"
        if not self.pick([a]):
            self.set_state("실패", f"{a} 팔 집기 실패. 물건 위치를 바꿔 다시 시작")
            return "집기 실패"
        self.note("스캐너 카메라 없음: 검수를 건너뛰고 다음 상품으로 본다", event={"kind": "scan_skipped"})
        item["status"] = "확인됨"
        self.banner = f"{item['sku']} 확인 ✓"
        if self.place(p["buffer_place"], [a]) != "놓음":
            item["status"] = "대기"
            self.set_state("실패", "전달대에 못 놓음")
            return "전달대에 못 놓음"
        self.banner = f"{item['sku']} 전달대 ✓ {a} → {b}"
        self.note(f"전달대에 놓음: 이제 {b} 팔이 집는다", event={"kind": "buffer", "from": a, "to": b})
        self.holder = None
        self.go_home([a])  # 놓은 팔을 빼야 다른 팔이 전달대에 들어간다
        if not self.pick([b]):
            item["status"] = "대기"
            self.set_state("실패", f"{b} 팔이 전달대에서 못 집음")
            return "전달대 집기 실패"
        end = self.place(p["place"], [b])
        self.go_home([b, a])
        top = self.cams.get("top")
        if top is not None:
            changed, frac = box_changed(self.box_base, top, self.rois["box"], self.lim["box_change"])
            item["status"] = "담음" if (changed and end == "놓음") else "확인 필요"
            self.note(f"상자 확인: 바뀐 비율 {frac:.3f} → {item['status']}", event={"kind": "box_check", "frac": frac})
        else:
            item["status"] = "담음" if end == "놓음" else "확인 필요"
        if item["status"] != "담음":
            self.set_state("확인 필요", "상자에 들어갔는지 사람이 확인")
            return "확인 필요"
        self.holder = None
        self.banner = "ORDER COMPLETE"
        self.set_state("완료", f"{item['name']} {item['sku']} 상자에 담음 (전달대 경유)")
        return "주문 완료"

    def run_relay(self):
        """3막 양팔 전달: 주문 흐름을 양팔로 (집기 → 스캔 → 건네기 → 받은 팔이 넣기)."""
        if self.other is None:
            raise RuntimeError("양팔 전달은 팔 두 개가 필요하다")
        return self.run_order(relay=True)

    def _run(self, mode):
        """도는 스레드. 모드별로 돌리고, 멈춤·오류를 처리하고, 시도 한 번을 기록한다."""
        t0, s0 = time.time(), dict(self.stats)
        result = "?"
        try:
            self.banner = ""
            result = {"pick": self.run_pick, "place": self.run_place, "relay": self.run_relay,
                      "buffer": self.run_buffer, "scan_ready": self.run_scan_ready, "scan": self.run_scan, "watch": self.run_watch}.get(mode, self.run_order)()
        except Halt:
            result = "정지"
            self.banner = "정지"
            self.set_state("정지", "사람이 멈춤. 자세 유지")
        except Exception as e:
            result = f"오류: {type(e).__name__}"
            self.session_open = False
            self.set_state("오류", f"{type(e).__name__}: {e}")
        finally:
            p = self.cfg["prompts"]
            prompts = {"scan": [], "pick": [p["pick"]], "place": [p["place"]],
                       "relay": [p["pick"], p["handover"].replace("{to}", "…"), p["relay_place"]],
                       "buffer": [p["pick"], p["buffer_place"], p["pick"], p["place"]]}.get(mode, [p["pick"], p["place"]])
            if mode not in ("watch", "scan_ready"):  # 이 둘은 로봇 시도가 아니다: 시험 기록에 남기지 않는다
                self._record({"mode": mode, "prompt": " / ".join(prompts), "result": result, "seconds": round(time.time() - t0, 1),
                              **{k: self.stats[k] - s0[k] for k in ("chunks", "refused", "trimmed", "empty_grasps")}})

    def _record(self, rec):
        arms = "both" if (rec.get("mode") in ("relay", "buffer") or len(self.moving_sides()) == 2) else self.active
        rec = {"t": time.strftime("%H:%M:%S"), "arm": arms, "holder": self.holder, "max_ee": rd.MAX_EE_M_S, **rec}
        self.trials = (self.trials + [rec])[-20:]
        TRIALS.parent.mkdir(parents=True, exist_ok=True)
        with TRIALS.open("a") as f:
            f.write(json.dumps({"date": time.strftime("%Y-%m-%d"), **rec}, ensure_ascii=False) + "\n")

    # --- 요청 ---
    def start(self, order=None, mode="order"):
        if mode not in ("order", "pick", "place", "relay", "buffer", "scan_ready", "scan", "watch"):
            raise ValueError("mode는 order, pick, place, relay, buffer, scan_ready, scan, watch")
        with self.lock:
            if self.running():
                raise RuntimeError("이미 도는 중")
            if mode in ("relay", "buffer") and self.other is None:
                raise RuntimeError("양팔 모드는 팔 두 개가 필요하다")
            if mode != "watch":
                self._need_power(["left", "right"] if mode in ("relay", "buffer") else None)
            if order:
                self.order = self._new_order({**self.cfg["order"], **order})
            elif self.order["complete"] or any(it["status"] != "대기" for it in self.order["items"]):
                self.order = self._new_order(self.cfg["order"])
            self.stop_flag.clear()
            self.thread = threading.Thread(target=self._run, args=(mode,), daemon=True)
            self.thread.start()
        return self.status()

    def stop(self):
        self.stop_flag.set()
        if self.thread is not None:
            self.thread.join(timeout=10)
        return self.status()

    def _all_sides(self):
        return [self.active] + ([self.masked] if self.other is not None else [])

    def home(self):
        if self.running():
            raise RuntimeError("도는 중에는 /home 을 할 수 없다. 먼저 /stop")
        self._need_power()
        self.go_home(self.moving_sides())
        self.set_state("대기", "시작 자세")
        return self.status()

    def _rest_target(self, side):
        p = self.poses_for(side)
        q0, g0 = self.rests.get(side, (None, 0.0))
        return (np.radians(p["rest"]), g0) if "rest" in p else (q0, g0)

    def _to_rest(self, side=None):
        """그 팔을 시작 자세를 거쳐 쉬는 자세로 (접힌 자세로 바로 가다 책상에 걸리지 않게). 쉬는 자세가 없으면 False."""
        side = side or self.active
        target, grip = self._rest_target(side)
        if target is None:
            return False
        arm = self.arm_of(side)
        q, g = self.read_side(side)
        if np.degrees(np.abs(q - target)).max() > 3:  # 이미 쉬는 자세면 시작 자세에 다녀오지 않는다
            rd.move_to(arm, self.home_of(side), g)
        rd.move_to(arm, target, grip)
        self.grip_cmds[side] = grip
        if side == self.active:
            self.grip_cmd = grip
        return True

    def _rest_all(self):
        """켜진 팔을 하나씩 쉬는 자세로. {side: 내려왔는지}. 힘 빠진 팔은 그대로 둔다 (참으로 본다)."""
        done = {}
        for side in self._all_sides():
            done[side] = self._to_rest(side) if self._powered(self.arm_of(side)) else True
        return done

    def rest(self):
        """쉬는 자세(저장한 rest, 없으면 켰을 때 자세)로. 켜진 팔 모두."""
        if self.running():
            raise RuntimeError("도는 중에는 /rest 를 할 수 없다. 먼저 /stop")
        self._need_power()
        missing = [s for s, ok in self._rest_all().items() if not ok]
        if missing:
            raise RuntimeError(f"쉬는 자세가 없다: {missing}")
        self.set_state("대기", "쉬는 자세")
        return self.status()

    def power(self, on):
        """모터 켜기: 두 팔 다 지금 자세 그대로 붙잡는다. 끄기: 팔마다 쉬는 자세로 내려온 뒤 그 자리에서 뺀다."""
        if self.running():
            raise RuntimeError("도는 중에는 못 바꾼다. 먼저 정지")
        if not hasattr(self.arm, "power"):
            raise RuntimeError("이 팔은 켜기·끄기를 지원하지 않는다")
        if on and self.dry:
            raise RuntimeError("--dry 로 띄웠다: 모터를 켤 수 없다")
        arms = [self.arm_of(s) for s in self._all_sides()]
        if on:
            for a in arms:
                a.power(True)
            if self.other is not None:
                self.masked_q = [float(x) for x in self.other.read().positions_rad]
            self.note("모터 켬: 지금 자세를 붙잡는다")
        else:
            missing = [s for s, ok in self._rest_all().items() if not ok]
            if missing:
                raise RuntimeError(f"쉬는 자세가 없어 그 자리에서 끄면 떨어진다({missing}). 팔을 받치고 Ctrl+C")
            for a in arms:
                a.power(False)
            self.note("모터 끔: 쉬는 자세에서 힘을 뺐다")
        self.set_state("대기", "모터 켬" if on else "모터 꺼짐")
        return self.status()

    def _need_power(self, sides=None):
        if self.dry:
            return
        off = [s for s in (sides or self.moving_sides()) if not self._powered(self.arm_of(s))]
        if off:
            raise RuntimeError(f"모터가 꺼져 있다({', '.join(off)}). 먼저 '모터 켜기'")

    def set_active(self, side):
        """움직이는 팔 바꾸기. 모터를 끈 상태에서만. 손목 화면, 저장 자세도 그 팔 것으로 바뀐다."""
        if side not in ("left", "right"):
            raise ValueError("팔은 left 또는 right")
        if side == self.active:
            return self.status()
        if self.running():
            raise RuntimeError("도는 중에는 못 바꾼다. 먼저 정지")
        if self.other is None:
            raise RuntimeError("팔이 하나만 연결돼 있다")
        if self._powered(self.arm) or self._powered(self.other):
            raise RuntimeError("모터를 끈 뒤에 바꾼다")
        self.arm, self.other = self.other, self.arm
        self.active, self.masked = side, ("right" if side == "left" else "left")
        self.cfg["active"] = side
        self.masked_q = [float(x) for x in self.other.read().positions_rad]
        if f"wrist_{side}" in self.cams.readers:
            self.cams.alias["wrist"] = f"wrist_{side}"
        self._load_poses()
        self.home_rad = np.radians(self.poses["home"]) if "home" in self.poses else None
        self.session_open = False
        self.note(f"움직이는 팔: {side}")
        self._save_settings()
        return self.status()

    # --- 설정 (대시보드에서 바꾸고 data/ui_settings_<설정파일>.json 에 남긴다) ---
    PROMPT_KEYS = ("pick", "place", "exception", "handover", "relay_place", "buffer_place")
    RANGES = (("pick_s", 5, 180), ("place_s", 5, 180), ("handover_s", 5, 180), ("retries", 0, 5),
              ("scan_deg", 10, 155), ("scan_deg_s", 5, 60))  # 스캔 폭은 손목 한도(±160)에서 여유 5도

    def settings(self):
        p, l = self.cfg["prompts"], self.lim
        return {"active": self.active, **{k: p[k] for k in self.PROMPT_KEYS}, **{k: l[k] for k, _, _ in self.RANGES},
                "arm_gap_m": l["arm_gap_m"], "both_arms": bool(self.cfg.get("both_arms")),
                "max_ee_m_s": rd.MAX_EE_M_S, "max_ee_cap": MAX_EE_CAP, "head_to_model": bool(self.cfg["head_to_model"])}

    def update_settings(self, body, save=True):
        if self.running():
            raise RuntimeError("도는 중에는 못 바꾼다. 먼저 정지")
        clean = {}
        for k in self.PROMPT_KEYS:
            if k in body:
                v = str(body[k]).strip()
                if not v or len(v) > 200:
                    raise ValueError(f"{k}: 1~200자")
                clean[k] = v
        for k, lo, hi in self.RANGES:
            if k in body:
                v = int(body[k])
                if not lo <= v <= hi:
                    raise ValueError(f"{k}: {lo}~{hi}")
                clean[k] = v
        if "max_ee_m_s" in body:
            v = float(body["max_ee_m_s"])
            if not 0.03 <= v <= MAX_EE_CAP:
                raise ValueError(f"손끝 속도 상한: 0.03~{MAX_EE_CAP} m/s (기본보다 올릴 수 없다)")
            clean["max_ee_m_s"] = v
        if "arm_gap_m" in body:
            v = float(body["arm_gap_m"])
            if not 0.06 <= v <= 0.40:
                raise ValueError("두 손끝 거리 하한: 0.06~0.40 m")
            clean["arm_gap_m"] = v
        for k in ("head_to_model", "both_arms"):
            if k in body:
                clean[k] = bool(body[k])
        if clean.get("both_arms") and self.other is None:
            raise ValueError("양팔로 움직이려면 팔 두 개가 연결돼 있어야 한다")
        for k in self.PROMPT_KEYS:
            if k in clean:
                if self.cfg["prompts"][k] != clean[k]:
                    self.session_open = False  # 지시문이 바뀌면 새 세션으로 (모델 기억이 섞이지 않게)
                self.cfg["prompts"][k] = clean[k]
        for k in [r[0] for r in self.RANGES] + ["arm_gap_m"]:
            if k in clean:
                self.lim[k] = clean[k]
        if "max_ee_m_s" in clean:
            rd.MAX_EE_M_S = clean["max_ee_m_s"]
        for k in ("head_to_model", "both_arms"):
            if k in clean:
                self.cfg[k] = clean[k]
        if "active" in body:
            self.set_active(body["active"])
        if clean:
            self.note("설정 바꿈:", ", ".join(f"{k}={v}" for k, v in clean.items()))
        if save:
            self._save_settings()
        return self.status()

    def _save_settings(self):
        if self.settings_path is None:
            return
        s = self.settings()
        s.pop("max_ee_cap")
        DATA.mkdir(exist_ok=True)
        self.settings_path.write_text(json.dumps(s, ensure_ascii=False, indent=1))

    # --- 계획 미리보기: 팔은 그대로 두고 Dream 묶음 하나를 받아 보여 준다 ---
    def preview(self, prompt=None, both=None):
        if self.running():
            raise RuntimeError("도는 중에는 못 본다")
        prompt = (prompt or "").strip() or self.cfg["prompts"]["pick"]
        sides = self.moving_sides(both)
        states = {s: self.read_side(s) for s in sides}
        t0 = time.time()
        with self.lock:
            plans = self._ask(states, prompt, True)
        n = self.n
        gap = self.lim["handover_gap_m"] if "hand" in prompt else self.lim["arm_gap_m"]
        try:
            rows, slow, cut = self._check_plans(states, plans, gap)
            verdict = f"통과: 앞 {rows}줄 실행, {slow:.1f}배 느리게" + (f" ({cut})" if cut else "")
        except ValueError as e:
            verdict = f"거부: {e}"
        arms = []
        for side, (qr, xyz) in plans.items():
            q, g = states[side]
            deg = np.degrees(qr[:, :n])
            arms.append({
                "side": side,
                "joints": [{"name": self.prof["joints"][i], "now": round(float(np.degrees(q[i])), 1),
                            "end": round(float(deg[-1, i]), 1), "min": round(float(deg[:, i].min()), 1),
                            "max": round(float(deg[:, i].max()), 1)} for i in range(n)],
                "grip": {"now": round(g, 2), "start": round(float(qr[0, n]), 2), "mid": round(float(qr[len(qr) // 2, n]), 2),
                         "end": round(float(qr[-1, n]), 2)},
                "xyz_start": np.round(xyz[0], 3).tolist(), "xyz_end": np.round(xyz[-1], 3).tolist(),
                "xyz_min_z": round(float(xyz[:, 2].min()), 3)})
        gap_min = None
        if len(plans) == 2:
            gap_min = round(float(np.linalg.norm(plans["left"][1] - plans["right"][1], axis=1).min()), 3)
        self.last_plan = {"t": time.strftime("%H:%M:%S"), "prompt": prompt, "seconds": round(time.time() - t0, 1),
                          "verdict": verdict, "arms": arms, "gap_min": gap_min}
        self.note(f"계획 미리보기: {verdict}")
        self._record({"mode": "preview", "prompt": prompt, "result": verdict, "seconds": self.last_plan["seconds"],
                      "chunks": 0, "refused": int(verdict.startswith("거부")), "trimmed": 0, "empty_grasps": 0})
        return self.status()

    def calibrate(self, color, x, y):
        img = self.cams.get("scanner")
        if img is None:
            raise ValueError("스캐너 화면이 없다")
        self.hsv[color] = sample_hsv(img, x, y)
        DATA.mkdir(exist_ok=True)
        (DATA / "hsv.json").write_text(json.dumps(self.hsv, ensure_ascii=False, indent=1))
        self.note(f"색 보정 {color}: {self.hsv[color]}")
        return self.status()

    def set_roi(self, name, rect):
        x0, y0, x1, y1 = rect
        self.rois[name] = [min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)]
        DATA.mkdir(exist_ok=True)
        (DATA / "rois.json").write_text(json.dumps(self.rois, indent=1))
        if name == "box" and self.cams.get("top") is not None:
            self.box_base = gray_roi(self.cams.get("top"), self.rois["box"])
        self.note(f"영역 {name}: {np.round(self.rois[name], 2).tolist()}")
        return self.status()

    def save_pose(self, name, deg=None):
        """지금 자세를 저장한다. deg(관절 각도 목록)를 주면 읽지 않고 그 값을 저장한다(팔은 /home 으로 옮긴다)."""
        if name not in ("home", "scan", "rest"):
            raise ValueError("자세 이름은 home, scan, rest")
        if deg is None:
            q, _ = self.reading()
        else:
            if self.running():
                raise RuntimeError("도는 중에는 자세를 바꿀 수 없다. 먼저 /stop")
            lim = self.prof["limits"]
            if len(deg) != len(lim) or any(not lo <= d <= hi for d, (lo, hi) in zip(deg, lim)):
                raise ValueError(f"각도 {len(lim)}개가 한도 {lim} 안에 있어야 한다")
            q = np.radians(np.asarray(deg, dtype=float))
        self.poses[name] = np.degrees(q).round(1).tolist()
        DATA.mkdir(exist_ok=True)
        self._poses_file().write_text(json.dumps(self.poses, indent=1))
        if name == "home":
            self.home_rad = q
        self.note(f"{name} 자세 저장(도): {self.poses[name]}")
        return self.status()

    def frame(self, name):
        img = self.cams.get(name)
        if img is None:
            img = np.zeros((480, 640, 3), np.uint8)
            cv2.putText(img, f"{name}: no camera", (20, 240), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
        h, w = img.shape[:2]
        roi = {"scanner": self.rois["scanner"], "top": self.rois["box"]}.get(name)
        if roi:
            color = (0, 255, 0) if (name == "scanner" and self.last_tag[0]) else (0, 200, 255)
            cv2.rectangle(img, (int(roi[0] * w), int(roi[1] * h)), (int(roi[2] * w), int(roi[3] * h)), color, 3)
        return cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()


# ---------- HTTP ----------

def make_server(cell, host="127.0.0.1", port=8091, lan=False):
    page = (HERE / "dashboard.html").read_bytes()

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _reply(self, code, payload, ctype="application/json"):
            data = payload if isinstance(payload, bytes) else json.dumps(payload, ensure_ascii=False, default=str).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            route = self.path.split("?", 1)[0]
            if route == "/status":
                self._reply(200, cell.status())
            elif route in ("/", "/dash"):
                self._reply(200, page, "text/html; charset=utf-8")
            elif route.startswith("/cam/") and route.endswith(".jpg"):
                self._reply(200, cell.frame(route[5:-4]), "image/jpeg")
            elif route == "/frame.jpg":
                self._reply(200, cell.frame("wrist"), "image/jpeg")
            else:
                self._reply(404, {"error": f"no such route: GET {route}"})

        def do_POST(self):
            route = self.path.split("?", 1)[0]
            if lan and self.client_address[0] != "127.0.0.1":
                return self._reply(403, {"error": "다른 기기에서는 보기만 된다"})
            try:
                n = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(n)) if n else {}
                if route == "/start":
                    out = cell.start(body.get("order"), body.get("mode", "order"))
                elif route == "/power":
                    out = cell.power(bool(body["on"]))
                elif route == "/settings":
                    out = cell.update_settings(body)
                elif route == "/preview":
                    out = cell.preview(body.get("prompt"), body.get("both"))
                elif route == "/stop":
                    out = cell.stop()
                elif route in ("/home", "/reset"):
                    out = cell.home()
                elif route == "/rest":
                    out = cell.rest()
                elif route == "/calib":
                    out = cell.calibrate(body["color"], float(body["x"]), float(body["y"]))
                elif route == "/pose":
                    out = cell.save_pose(body["name"], body.get("deg"))
                elif route == "/roi":
                    out = cell.set_roi(body["name"], [float(v) for v in body["rect"]])
                else:
                    return self._reply(404, {"error": f"no such route: POST {route}"})
            except RuntimeError as e:
                return self._reply(409, {"error": str(e)})
            except (ValueError, KeyError, json.JSONDecodeError) as e:
                return self._reply(400, {"error": str(e)})
            self._reply(200, out)

    return http.server.ThreadingHTTPServer(("0.0.0.0" if lan else host, port), Handler)


# ---------- 조립 ----------

def build(args, cfg, say):
    """(움직이는 팔, 쉬는 팔 또는 None, 쉬는 팔 자세, 카메라, Dream, 모의 세계). SO-101은 모두 힘 빠진 채로 연다:
    대시보드 '모터 켜기'를 눌러야 힘이 들어간다."""
    prof_name = cfg["arm"]
    if args.mock:
        world = MockWorld(len(PROFILES[prof_name]["joints"]))
        cams = Cameras({"wrist": FnCam(lambda: cv2.imread(str(HERE / "last_wrist.jpg"))), "top": FnCam(world.top),
                        "scanner": FnCam(world.scanner)})
        if cfg["cameras"].get("scanner") == "top":
            cams.readers.pop("scanner")
            cams.alias["scanner"] = "top"
        masked = [0.0] * len(PROFILES[prof_name]["joints"])
        other = MockWorld(len(PROFILES[prof_name]["joints"]), first_empty=False)  # 쉬는 팔·받는 팔 (모의)
        return world, other, masked, cams, MockDream(cfg["active"]), world
    cam_cfg = dict(cfg["cameras"])
    if cam_cfg.get("wrist_left") or cam_cfg.get("wrist_right"):
        cam_cfg.pop("wrist", None)  # 팔별 손목 카메라를 주면 'wrist'는 움직이는 팔 것을 가리키는 별칭
    shared = cam_cfg.get("scanner") == "top"  # 스캐너를 따로 두지 않는다: 쥔 물건을 위 카메라에 보여 준다
    if shared:
        cam_cfg.pop("scanner")
    cams = Cameras({k: open_camera(v) for k, v in cam_cfg.items()})
    if shared:
        cams.alias["scanner"] = "top"
    if f"wrist_{cfg['active']}" in cams.readers:
        cams.alias["wrist"] = f"wrist_{cfg['active']}"
    other = None
    if prof_name == "so101":
        from robots import config as rconfig
        from robots.config import SO101_REST_RAD
        app = rconfig.load(HERE / cfg["robot_config"])
        side = cfg["active"]
        mside = "right" if side == "left" else "left"
        # 힘 빠진 채로 연다 (보정 파일이 팔과 다르면 드라이버가 먼저 거부한다). 관절이 한도 밖이면 시작하지 않는다
        arm = So101Arm(app.follower_l if side == "left" else app.follower_r, side, energize=False)
        q = arm.read().positions_rad
        lo = np.radians([l for l, _ in PROFILES["so101"]["limits"]])
        hi = np.radians([h for _, h in PROFILES["so101"]["limits"]])
        if not (np.isfinite(q).all() and ((q >= lo) & (q <= hi)).all()):
            arm.torque_off()
            raise SystemExit(f"켜기 전 관절 값이 이상하다(도): {np.degrees(q).round(1)}. 보정 파일·팔 자세 확인")
        say("움직이는 팔", side, "관절(도):", np.degrees(q).round(1))
        masked = list(SO101_REST_RAD[mside][:5])
        try:
            other = So101Arm(app.follower_r if mside == "right" else app.follower_l, mside, energize=False)
            masked = [float(x) for x in other.read().positions_rad]
            say("쉬는 팔", mside, "관절(도):", np.degrees(masked).round(1))
        except Exception as e:  # 한 팔 설정(포트 none)이나 연결 안 된 팔: 쉬는 팔 없이 간다
            other = None
            say("쉬는 팔 없음:", str(e).splitlines()[0][:100])
    else:
        arm = rd.open_arm()  # reBot: 켜기 전 영점 검사 포함
        if args.dry:
            arm = DryArm(arm)
        masked = rd.LEFT_REST
    return arm, other, masked, cams, RealDream(PROFILES[prof_name]["ik"]), None


def selftest():
    # 색 태그: 초록 사각형은 찾고, 회색은 못 찾고, 빨강(0/180 경계)도 찾는다
    img = np.full((480, 640, 3), 90, np.uint8)
    assert find_tag(img, ROI_DEFAULT["scanner"], HSV_DEFAULT, 0.04)[0] is None
    cv2.rectangle(img, (260, 180), (380, 300), SKU_COLORS["green"], -1)
    assert find_tag(img, ROI_DEFAULT["scanner"], HSV_DEFAULT, 0.04)[0] == "green"
    img[:] = (30, 30, 200)
    assert find_tag(img, ROI_DEFAULT["scanner"], HSV_DEFAULT, 0.04)[0] == "red"
    spec = sample_hsv(img, 0.5, 0.5)
    assert tag_mask(img, spec).mean() > 0.9
    # 전체 흐름(모의): 헛손질 1회 → 다시 집기 → 손목 회전으로 첫 태그 발견 → 넣기 → 상자 확인 → 두 번째 → 주문 완료
    global EVENTS, TRIALS
    EVENTS = pathlib.Path("/tmp/claude-1000/s/247349193817/scratchpad/cell_test/cell.jsonl")
    TRIALS = EVENTS.with_name("trials.jsonl")
    cfg = load_config(None)
    cfg["limits"]["scan_deg_s"] = 120
    args = types.SimpleNamespace(mock=True, dry=False)
    arm, other, masked, cams, dream_client, world = build(args, cfg, print)
    cell = Cell(cfg, arm, masked, cams, dream_client, say=lambda *a: None, mock_world=world)
    cell.other = other
    cell.rois = json.loads(json.dumps(ROI_DEFAULT))
    cell.hsv = json.loads(json.dumps(HSV_DEFAULT))
    time.sleep(0.3)
    cell.start()
    cell.thread.join(timeout=120)
    s = cell.status()
    assert s["state"] == "주문 완료", (s["state"], s["detail"], s["log"])
    assert s["stats"]["empty_grasps"] >= 1 and all(it["status"] == "담음" for it in s["order"]["items"]), s
    assert all(it["scanned"] for it in s["order"]["items"]), s["order"]  # 태그를 실제로 읽은 상품
    # 스캐너가 없으면: 검수를 건너뛰고 끝까지 가되, 스캔했다고 표시하지 않는다
    scanner = cell.cams.readers.pop("scanner")
    world.attempt, world.in_box, world.item = 1, 0, 0
    cell.start()
    cell.thread.join(timeout=120)
    o = cell.status()["order"]
    assert o["complete"] and not any(it["scanned"] for it in o["items"]), o
    # 스캐너 대신 위 카메라: 뒤집힌 물건을 쥔 채 손목을 돌려 위 카메라에 색종이를 보여 준다
    cell.cams.alias["scanner"] = "top"
    world.attempt, world.in_box, world.item = 1, 0, 0
    cell.start()
    cell.thread.join(timeout=120)
    assert cell.order["complete"] and all(it["scanned"] for it in cell.order["items"]), cell.status()
    assert any("태그 발견: 손목" in l for l in EVENTS.read_text().splitlines()[-60:])
    # 스캔만: 준비 → 물려 주기 → 닫고 스캔. 빈손이면 손목을 돌리지 않는다. 이동 도중 정지도 그 자리에서 듣는다
    cell.poses["scan"] = [20.0] * cell.n
    for attempt, want in ((1, "확인: green"), (0, "빈손")):
        for mode in ("scan_ready", "scan"):
            world.attempt, world.item = attempt, 0
            cell.start(mode=mode)
            cell.thread.join(timeout=60)
        assert cell.trials[-1]["result"] == want, (cell.trials[-1], cell.log_lines)
    # 구역 감시: 모터가 꺼져 있어도 되고, 놓으면 확인, 치우면 지워지고, 다른 물건이면 그 상품으로
    world.power(False)
    world.item, world.holding = 1, False
    cell.start(mode="watch")
    for hold, want in ((True, ["대기", "확인됨"]), (False, ["대기", "대기"])):
        world.holding = hold
        time.sleep(1.5)
        assert [it["status"] for it in cell.order["items"]] == want, (hold, cell.order, cell.last_tag)
    n_trials = len(cell.trials)
    assert cell.stop()["state"] == "정지" and len(cell.trials) == n_trials
    world.power(True)
    cell.poses["scan"] = [90.0] * cell.n
    cell.start(mode="scan_ready")
    time.sleep(1.5)
    assert cell.stop()["state"] == "정지" and np.degrees(world.q).max() < 80, np.degrees(world.q)
    del cell.poses["scan"]
    del cell.cams.alias["scanner"]
    cell.cams.readers["scanner"] = scanner
    world.attempt, world.in_box, world.item = 0, 0, 0
    # 멈춤: 도는 중 stop 하면 '정지'
    cell.start()
    time.sleep(1.0)
    assert cell.stop()["state"] == "정지"
    assert cell.trials[-1]["mode"] == "order" and cell.trials[-1]["result"] == "정지", cell.trials[-1]
    # 대시보드 기능: 집기만, 계획 미리보기, 설정 검사, 모터 끄면 시작 거부
    cell.rests = {"left": (np.zeros(cell.n), 0.0), "right": (np.zeros(cell.n), 0.0)}
    cell.start(mode="pick")
    cell.thread.join(timeout=60)
    assert cell.trials[-1]["mode"] == "pick" and cell.trials[-1]["result"] in ("잡음", "집기 실패"), cell.trials[-1]
    cell.preview("pick up the plush toy")
    assert cell.last_plan["verdict"] and len(cell.last_plan["arms"][0]["joints"]) == cell.n, cell.last_plan
    for bad in ({"max_ee_m_s": MAX_EE_CAP * 2}, {"pick_s": 999}, {"pick": ""}):
        try:
            cell.update_settings(bad, save=False)
            raise AssertionError(f"설정 검사 통과하면 안 됨: {bad}")
        except ValueError:
            pass
    cell.update_settings({"pick_s": 20, "pick": "pick up the toy"}, save=False)
    assert cell.lim["pick_s"] == 20 and cell.cfg["prompts"]["pick"] == "pick up the toy"
    cell.power(False)
    try:
        cell.start()
        raise AssertionError("모터가 꺼졌는데 시작됨")
    except RuntimeError:
        pass
    cell.power(True)
    # 양팔 전달(모의): 집기 → 건네기(받는 팔이 닫고 주는 팔이 벌림) → 받은 팔이 넣기
    world.attempt, world.in_box, world.item = 1, 0, 0  # 다음 집기는 헛손질 없이, 상자는 비우고
    cell.start(mode="relay")
    cell.thread.join(timeout=120)
    t = cell.trials[-1]
    assert t["mode"] == "relay" and t["result"] == "주문 완료", (t, cell.log_lines)
    handovers = [e for e in map(json.loads, EVENTS.read_text().splitlines()) if e.get("kind") == "handover"]
    assert len(handovers) >= 2, handovers  # 상품 두 개 모두 건넸다
    # 전달대 경유(모의): 오른팔 집기 → 전달대에 놓기 → 왼팔 집기 → 상자에 넣기 (상품 하나)
    world.attempt, world.in_box, world.item = 1, 0, 0
    cell.other.attempt, cell.other.in_box, cell.other.item = 1, 0, 0
    cell.start(mode="buffer")
    cell.thread.join(timeout=120)
    t = cell.trials[-1]
    assert t["mode"] == "buffer" and t["result"] == "주문 완료", (t, cell.log_lines[-12:])
    assert any(e.get("kind") == "buffer" for e in map(json.loads, EVENTS.read_text().splitlines()))
    # 두 손끝 거리 하한: 가까워지는 줄부터 자르고, 처음부터 가까우면 거부
    plans = {"left": (np.zeros((48, cell.n + 1)), np.tile([0.3, -0.03, 0.1], (48, 1))),
             "right": (np.zeros((48, cell.n + 1)), np.tile([0.3, 0.03, 0.1], (48, 1)))}
    states = {"left": (np.zeros(cell.n), 1.0), "right": (np.zeros(cell.n), 1.0)}
    plans["right"][1][5:] = [0.3, 0.01, 0.1]  # 6cm에서 시작해 2cm로 더 다가간다 → 5줄까지만
    assert cell._check_plans(states, plans, 0.12)[0] == 5
    plans["right"][1][1:] = [0.3, 0.2, 0.1]  # 붙어 있다가 멀어지는 건 된다
    assert cell._check_plans(states, plans, 0.12)[0] == rd.EXEC_ROWS
    plans["right"][1][10:] = [0.3, -0.02, 0.1]
    plans["right"][1][:10] = [0.3, 0.2, 0.1]
    assert cell._check_plans(states, plans, 0.12)[0] == 10
    cell.update_settings({"both_arms": True}, save=False)
    cell.preview("pick up the plush toy")
    assert len(cell.last_plan["arms"]) == 2 and cell.last_plan["gap_min"] is not None, cell.last_plan
    for bad in ([0.0] * 99, [999.0] * len(cell.prof["limits"])):  # 각도 직접 지정: 개수·한도 밖은 거부(파일에 안 씀)
        try:
            cell.save_pose("home", bad)
            raise AssertionError(f"잘못된 각도를 받음: {bad[:3]}")
        except ValueError:
            pass
    cams.close()
    print("자가 검사 통과")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--config")
    ap.add_argument("--mock", action="store_true")
    ap.add_argument("--dry", action="store_true", help="모터를 켜지 않는다 (카메라·모델·검사만)")
    ap.add_argument("--port", type=int, default=8091)
    ap.add_argument("--lan", action="store_true", help="다른 노트북에서 대시보드를 보게 연다 (조작은 이 노트북에서만)")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    cfg = load_config(a.config)
    if cfg.get("max_ee_m_s"):  # 첫 실물 시험용으로 손끝 속도 상한을 낮출 때만 (올리지는 못하게)
        rd.MAX_EE_M_S = min(rd.MAX_EE_M_S, float(cfg["max_ee_m_s"]))
    if a.mock:  # 모의 시험이 실제 시도 기록에 섞이지 않게
        global EVENTS, TRIALS
        EVENTS, TRIALS = EVENTS.with_name("mock_cell.jsonl"), TRIALS.with_name("mock_trials.jsonl")
    log = open(HERE / "run.log", "a")

    def say(*parts):
        line = " ".join(str(x) for x in parts)
        print(line, flush=True)
        log.write(f"{time.strftime('%H:%M:%S')} [cell] {line}\n")
        log.flush()

    arm, other, masked, cams, dream_client, world = build(a, cfg, say)
    cell = Cell(cfg, arm, masked, cams, dream_client, say=say, mock_world=world)
    cell.other, cell.dry = other, a.dry
    if world is None and other is not None and cell.prof["ik"] == "so101_faas":
        cell.points = ArmPoints(cell.prof["ik"])
    for side, x in ((cell.active, arm), (cell.masked, other)):  # 켰을 때 자세 = 쉬는 자세 (따로 저장하면 그 값)
        if x is not None:
            r = x.read()
            cell.rests[side] = (np.asarray(r.positions_rad, float)[:cell.n], float(np.clip(r.gripper, 0, 1)))
    if a.config:  # 대시보드에서 바꾼 설정: 설정 파일마다 따로 (집 시험 설정이 대회 설정에 섞이지 않게)
        cell.settings_path = DATA / f"ui_settings_{pathlib.Path(a.config).stem}.json"
        saved = load_json(cell.settings_path, {})
        if saved:
            try:
                cell.update_settings(saved, save=False)
            except (ValueError, RuntimeError) as e:
                say("저장된 대시보드 설정을 못 씀:", e)
    srv = make_server(cell, port=a.port, lan=a.lan)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    say(f"셀 준비 ({'모의' if a.mock else 'DRY: 모터 못 켬' if a.dry else '실물, 모터 꺼짐 → 대시보드에서 켠다'}): "
        f"http://127.0.0.1:{a.port}/dash  | Ctrl+C = 멈추고 내려가 모터 끔")
    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        say("멈춤 요청.")
    finally:
        srv.shutdown()
        cell.stop()
        arm = cell.arm  # 대시보드에서 팔을 바꿨을 수 있다
        rested = {}
        try:
            if cfg["arm"] == "rebot" and not a.dry:
                if cell.home_rad is not None:
                    rd.move_to(arm, cell.home_rad, 1.0)
                rd.move_to(arm, np.zeros(6), 0.0)  # reBot 앉은 자세 = 모터 0도
            if cfg["arm"] == "so101":
                for side in cell._all_sides():  # 팔마다 하나씩: 시작 자세를 거쳐 우리 쉬는 자세(접힘)까지
                    try:
                        rested[side] = cell._to_rest(side) if cell._powered(cell.arm_of(side)) else True
                    except Exception as e:
                        say(f"{side} 팔 쉬는 자세로 못 감: {e}")
        finally:
            if cfg["arm"] == "so101":
                for side in cell._all_sides():  # 내려왔으면 그 자리에서, 못 내려왔으면 드라이버가 천천히 접고 끈다
                    try:
                        cell.arm_of(side).torque_off(at_rest=rested.get(side, False))
                    except Exception as e:
                        say(f"{side} 팔 끄기 실패: {e} → 팔을 받치고 전원을 끈다")
            else:
                arm.torque_off()
            cams.close()
            say("모터 끔. 끝.")


if __name__ == "__main__":
    main()
