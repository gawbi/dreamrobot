"""한 팔 reBot을 Dream Labs 공식 상주 모드(`dreamcli robot up`)와 같은 HTTP 통로로 연다.

공식 실행기는 reBot 한 팔을 받지 않는다. 그래서 run_dream.py에서 실물로 검증한 부분(켜기 전 영점 검사,
묶음 검사 check_chunk, 천천히 이동, 가짜 왼팔 우회)을 그대로 쓰고, 그 위에 공식과 같은 경로를 연다.
위쪽(robotctl.py, MCP, 음성)은 팔이 무엇이든 http://127.0.0.1:8091 만 부르면 된다.

    GET  /status            지금 상태(JSON)
    GET  /frame.jpg         지금 손목 화면 한 장 (공식에는 없는 경로)
    POST /home              시작 자세로 올라가 그리퍼를 벌린다
    POST /start             {"prompt": "...", "seconds": 90} 한 번 시도. 끝 판정이 나면 스스로 멈추고 시작 자세로 간다
    POST /stop              그 자리에서 멈추고 자세를 유지한다
    POST /prompt            {"prompt": "..."} 도는 중에 지시문만 바꾼다
    POST /reset             /home 과 같다

실행 (사람이 터미널에서 직접. Ctrl+C = 멈추고 앉은 자세로 내려가 토크 끔):
    .venv/bin/python station1.py              실물 팔 + 실물 카메라 + Dream API
    .venv/bin/python station1.py --mock-arm   모의 팔·저장된 사진 + 실제 Dream API (팔 없이 통로 시험, 호출 비용 듦)
    .venv/bin/python station1.py --mock       전부 모의 (비용 없음)
자가 검사: .venv/bin/python station1.py --selftest
"""
import argparse
import base64
import http.server
import json
import pathlib
import signal
import sys
import threading
import time
import types

import numpy as np

import run_dream as rd

HERE = pathlib.Path(__file__).parent
API_PORT = 8091  # 공식 상주 모드와 같은 포트. 둘을 동시에 띄우지 않는다
RUNS = HERE / "experiments/runs.jsonl"
SHOTS = HERE / "experiments/frames"
MAX_REFUSED = 3  # 묶음 검사 거부가 연달아 이만큼이면 그 시도를 끝낸다
DEFAULT_SECONDS = 90.0


class Judge:
    """끝 판정: 그리퍼를 닫고, 닫은 채 LIFT_M 넘게 들고, 잡은 곳에서 MOVE_M 넘게 옮긴 뒤 벌리면 '넣음'.

    모델이 낸 손끝 경로(xyz)와 그리퍼 명령으로 판단한다. 실제로 물체가 들렸는지는 모른다:
    그건 끝난 뒤 사진으로 확인한다(robotctl.py look, 에이전트가 판정).
    """
    CLOSED, OPEN = 0.10, 0.20  # 그리퍼 명령 0 닫힘 .. 1 벌림. 둘 사이는 이전 상태 유지
    LIFT_M, MOVE_M = 0.04, 0.06

    def __init__(self):
        self.closed = False
        self.grasp = None  # 닫은 순간의 손끝 위치
        self.lifted = False
        self.min_z, self.max_move, self.drops = 9.0, 0.0, 0

    def update(self, xyz_rows, grip_rows):
        """실행한 줄들을 넣는다. '넣음'이면 True."""
        for p, g in zip(np.asarray(xyz_rows, float), np.asarray(grip_rows, float)):
            self.min_z = min(self.min_z, p[2])
            if not self.closed and g < self.CLOSED:
                self.closed, self.grasp, self.lifted = True, p.copy(), False
            elif self.closed:
                self.lifted |= p[2] - self.grasp[2] >= self.LIFT_M
                move = float(np.linalg.norm(p[:2] - self.grasp[:2]))
                self.max_move = max(self.max_move, move if self.lifted else 0.0)
                if g > self.OPEN:
                    if self.lifted and move >= self.MOVE_M:
                        return True
                    self.drops += self.lifted  # 들었다가 옮기지 못하고 벌림
                    self.closed = False
        return False


# ---------- 모의 장치 (팔 없이 전체 흐름 시험) ----------

class MockArm:
    def __init__(self):
        self.q, self.g = np.zeros(6), 0.0

    def read(self):
        return types.SimpleNamespace(positions_rad=self.q.copy(), gripper=self.g)

    def write(self, q, grip):
        self.q, self.g = np.asarray(q, float).copy(), float(grip)

    def torque_off(self):
        pass


class MockCamera:
    def __init__(self):
        import cv2
        img = cv2.imread(str(HERE / "last_wrist.jpg"))
        self.img = img if img is not None else np.full((720, 1280, 3), 128, np.uint8)

    def read(self):
        return self.img.copy()

    def close(self):
        pass


class MockDream:
    """집기 → 들기 → 왼쪽으로 옮기기 → 벌리기를 차례로 내는 가짜 모델. 관절은 그대로 두고 손끝 경로만 꾸민다."""
    PHASES = [  # (시작 xyz, 끝 xyz, 시작 그리퍼, 끝 그리퍼)
        ((0.40, -0.12, 0.20), (0.40, -0.12, 0.05), 1.0, 1.0),
        ((0.40, -0.12, 0.05), (0.40, -0.12, 0.03), 1.0, 0.0),
        ((0.40, -0.12, 0.03), (0.40, -0.12, 0.13), 0.0, 0.0),
        ((0.40, -0.12, 0.13), (0.39, 0.07, 0.14), 0.0, 0.0),
        ((0.39, 0.07, 0.14), (0.39, 0.07, 0.14), 0.0, 1.0),
    ]

    def __init__(self):
        self.k = 0

    def policy(self, cfg):
        pass

    def wait_for_ik(self, s):
        pass

    def set_observation(self, video, state):
        pass

    def get_action(self, commanded):
        a, b, ga, gb = self.PHASES[min(self.k, len(self.PHASES) - 1)]
        self.k += 1
        t = np.clip(np.arange(48) / (rd.EXEC_ROWS - 1), 0, 1)[:, None]
        xyz = np.asarray(a) + (np.asarray(b) - np.asarray(a)) * t
        grip = ga + (gb - ga) * t
        q = np.tile(np.asarray(commanded["q_r_chunk"], float), (48, 1))
        return {"q_r_chunk": np.hstack([q, grip]).tolist(), "per_key": {"action.right_eef_xyz": xyz.tolist()}}


class RealSenseCamera:
    def __init__(self):
        import pyrealsense2 as rs
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
        self.pipe.start(cfg)

    def read(self):
        return np.asanyarray(self.pipe.wait_for_frames().get_color_frame().get_data()).copy()

    def close(self):
        self.pipe.stop()


class RealDream:
    """dream.DreamClient에 reBot 한 팔 설정(가짜 왼팔 우회)으로 세션을 연다."""

    def __init__(self):
        import dream
        self.errors = dream.DreamError
        self.c = dream.DreamClient()

    def open(self):
        self.c.policy({"checkpoint": "dreamlabs/dream-1-beta", "embodiment": rd.EMB,
                       "ik": {"arm": "seeed_faas", "head": "eef", "solve": "traj"}, "action_hz": 20})
        self.c.wait_for_ik(60)

    def __getattr__(self, name):
        return getattr(self.c, name)


# ---------- 상주 실행기 ----------

class Busy(Exception):
    """지금 상태에서 할 수 없는 요청 (HTTP 409)."""


class Station:
    def __init__(self, arm, cam, dream_client, log=print):
        self.arm, self.cam, self.dream, self.say = arm, cam, dream_client, log
        self.lock = threading.Lock()  # 상태 전환
        self.cam_lock = threading.Lock()
        self.state = "sit"  # sit → home ↔ running → holding
        self.prompt = rd.PROMPT
        self.run = None  # 마지막 시도의 요약
        self.thread = None
        self.stop_flag = threading.Event()
        self.tcp, self.session_open = None, False

    # --- 공통 ---
    def frame(self):
        with self.cam_lock:
            return self.cam.read()

    def jpeg(self, bgr, size=(640, 360), quality=85):
        import cv2
        small = cv2.resize(bgr, size, interpolation=cv2.INTER_AREA)
        return cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, quality])[1].tobytes()

    def status(self):
        q, g = rd.reading(self.arm)
        return {"server": "station1", "arm": "rebot", "arms": 1, "state": self.state, "prompt": self.prompt,
                "joints_deg": np.degrees(q).round(1).tolist(), "grip": round(g, 2),
                "tcp": None if self.tcp is None else np.round(self.tcp, 3).tolist(), "run": self.run}

    # --- 전환 ---
    def home(self):
        with self.lock:
            if self.state == "running":
                raise Busy("시도 중에는 /home 을 할 수 없다. 먼저 /stop")
            self._go_home()
        return self.status()

    def _go_home(self):
        rd.move_to(self.arm, np.radians(rd.HOME_DEG), rd.reading(self.arm)[1])
        rd.move_to(self.arm, np.radians(rd.HOME_DEG), 1.0)
        for _ in range(20):  # 그리퍼가 다 벌어질 때까지. 덜 벌어진 값을 모델에 주지 않는다
            g0 = rd.reading(self.arm)[1]
            time.sleep(0.3 if not isinstance(self.arm, MockArm) else 0)
            if abs(rd.reading(self.arm)[1] - g0) < 0.01:
                break
        self.state = "home"

    def start(self, prompt=None, seconds=DEFAULT_SECONDS):
        with self.lock:
            if self.state == "running":
                raise Busy("이미 시도 중이다")
            if prompt:
                self.prompt = str(prompt)
            if self.state != "home":
                self._go_home()
            self.stop_flag.clear()
            rid = time.strftime("%m%d_%H%M%S")
            self.run = {"id": rid, "prompt": self.prompt, "seconds": float(seconds), "started": time.time(),
                        "elapsed_s": 0.0, "chunks": 0, "refused": 0, "result": None, "reason": None}
            self.state = "running"
            self.thread = threading.Thread(target=self._run, args=(float(seconds),), daemon=True)
            self.thread.start()
        return self.status()

    def stop(self):
        self.stop_flag.set()
        if self.thread is not None:
            self.thread.join(timeout=10)
        return self.status()

    def set_prompt(self, prompt):
        if not str(prompt).strip():
            raise ValueError("prompt 가 비었다")
        self.prompt = str(prompt)
        return self.status()

    # --- 한 번의 시도 ---
    def _run(self, seconds):
        run, judge = self.run, Judge()
        SHOTS.mkdir(parents=True, exist_ok=True)
        before = self.frame()
        (SHOTS / f"{run['id']}_before.jpg").write_bytes(self.jpeg(before, (960, 540)))
        t0, fresh, refused, end = time.monotonic(), True, 0, None
        black = base64.b64encode(self.jpeg(np.zeros((360, 640, 3), np.uint8))).decode()

        def see(q_rad, g):
            img = self.frame()
            self.dream.set_observation(
                {"video.head": black, "video.wrist_l": black, "video.wrist_r": base64.b64encode(self.jpeg(img)).decode()},
                {"state.right_arm": [float(x) for x in q_rad], "state.left_arm": rd.LEFT_REST,
                 "state.right_grip": [float(g)], "state.left_grip": [1.0], "prompt": self.prompt})
            return img

        try:
            if not self.session_open:
                self.dream.open()
                self.session_open = True
            while end is None:
                if self.stop_flag.is_set():
                    end = ("멈춤", "/stop")
                    break
                if time.monotonic() - t0 > seconds:
                    end = ("실패", "시간 초과")
                    break
                q, grip = rd.reading(self.arm)
                for attempt in range(2):
                    try:
                        for _ in range(9 if fresh else 1):
                            see(q, grip)
                            if fresh and not isinstance(self.arm, MockArm):
                                time.sleep(0.2)
                        fresh = False
                        out = self.dream.get_action(commanded={"q_r_chunk": q.tolist(), "q_l_chunk": rd.LEFT_REST})
                        break
                    except getattr(self.dream, "errors", ()) as e:  # 10초 넘게 쉬면 서버가 세션을 끊는다
                        if attempt:
                            raise
                        self.say("세션이 끊겨 새로 연다:", str(e).splitlines()[0][:80])
                        self.dream.open()
                        fresh = True
                qr = np.asarray(out["q_r_chunk"], float)
                xyz = np.asarray(out["per_key"]["action.right_eef_xyz"], float)
                try:
                    rows, slow, note = rd.check_chunk(qr, xyz, q)
                except ValueError as e:
                    refused += 1
                    run["refused"] += 1
                    self.say(f"[{run['chunks']}] 거부: {e}")
                    if refused >= MAX_REFUSED:
                        end = ("실패", f"묶음 검사 거부 {refused}회 연속: {e}")
                    continue
                refused = 0
                rows = max(2, min(rows, int(rd.MAX_PLAY_S * 20 / slow)))
                self.say(f"[{run['chunks']}] 손끝 {xyz[0].round(3)} -> {xyz[rows - 1].round(3)} | 그리퍼 {grip:.2f} -> "
                         f"{qr[rows - 1, 6]:.2f} | {rows}줄 {slow:.1f}배 느리게 {note}")
                rd.play(self.arm, q, qr, rows, slow, see, stop=self.stop_flag.is_set)
                self.tcp = xyz[rows - 1]
                run["chunks"] += 1
                run["elapsed_s"] = round(time.monotonic() - t0, 1)
                if judge.update(xyz[:rows], qr[:rows, 6]):
                    end = ("넣음", "들어 올려 옮긴 뒤 벌림")
        except Exception as e:  # 통신·장치 오류: 멈추고 자세 유지, 상태에 남긴다
            end = ("오류", f"{type(e).__name__}: {e}")
            self.session_open = False
        run.update(result=end[0], reason=end[1], elapsed_s=round(time.monotonic() - t0, 1), lifted=bool(judge.lifted),
                   drops=int(judge.drops), min_z=round(float(judge.min_z), 3), max_move=round(float(judge.max_move), 3))
        self.say(f"=== 시도 {run['id']} 끝: {end[0]} ({end[1]}), {run['chunks']}묶음 {run['elapsed_s']}초")
        if end[0] in ("넣음", "실패"):  # 스스로 끝난 시도는 시작 자세로 돌아가 다음 시도와 사진을 준비한다
            self._go_home()
        else:
            self.state = "holding"
        after = self.frame()
        (SHOTS / f"{run['id']}_after.jpg").write_bytes(self.jpeg(after, (960, 540)))
        run["before"], run["after"] = f"experiments/frames/{run['id']}_before.jpg", f"experiments/frames/{run['id']}_after.jpg"
        RUNS.parent.mkdir(parents=True, exist_ok=True)
        with RUNS.open("a") as f:
            f.write(json.dumps(run, ensure_ascii=False) + "\n")

    # --- 끝내기 ---
    def shutdown(self):
        self.stop()
        try:
            self.say("시작 자세를 거쳐 앉은 자세로 돌아간다.")
            rd.move_to(self.arm, np.radians(rd.HOME_DEG), 1.0)
            rd.move_to(self.arm, np.zeros(6), 0.0)  # 앉은 자세 = 모터 0도
            time.sleep(0.5)
        finally:
            self.arm.torque_off()
            self.cam.close()
            self.say("토크 끔. 끝.")


# ---------- HTTP 통로 (공식 robots/station_api.py와 같은 경로·응답 규칙) ----------

def make_server(station, host="127.0.0.1", port=API_PORT):
    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _reply(self, code, payload, ctype="application/json"):
            data = payload if isinstance(payload, bytes) else json.dumps(payload, ensure_ascii=False, default=str).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            route = self.path.split("?", 1)[0]
            if route == "/status":
                self._reply(200, station.status())
            elif route == "/frame.jpg":
                self._reply(200, station.jpeg(station.frame(), (960, 540)), "image/jpeg")
            else:
                self._reply(404, {"error": f"no such route: GET {route}"})

        def do_POST(self):
            route = self.path.split("?", 1)[0]
            try:
                n = int(self.headers.get("Content-Length") or 0)
                raw = self.rfile.read(n) if n else b""
                body = json.loads(raw) if raw.strip() else {}
                if not isinstance(body, dict):
                    raise ValueError("body must be a JSON object")
                if route == "/start":
                    result = station.start(body.get("prompt"), float(body.get("seconds", DEFAULT_SECONDS)))
                elif route == "/stop":
                    result = station.stop()
                elif route in ("/home", "/reset"):
                    result = station.home()
                elif route == "/prompt":
                    if "prompt" not in body:
                        raise ValueError("body must be a JSON object with a 'prompt' key")
                    result = station.set_prompt(body["prompt"])
                else:
                    return self._reply(404, {"error": f"no such route: POST {route}"})
            except Busy as e:
                return self._reply(409, {"error": str(e)})
            except (ValueError, json.JSONDecodeError) as e:
                return self._reply(400, {"error": str(e)})
            except Exception as e:
                return self._reply(500, {"error": f"{type(e).__name__}: {e}"})
            self._reply(200, result)

    return http.server.ThreadingHTTPServer((host, port), Handler)


def selftest():
    # 끝 판정: 12-13 피카츄 성공 기록(묶음마다 첫 줄과 끝 줄)은 '넣음', 22:32 약통 기록(들었다가 옮기지 못함)은 아님
    pika = [((0.417, -0.118, 0.028), 0.29), ((0.417, -0.116, 0.034), 0.01), ((0.413, -0.081, 0.087), 0.02),
            ((0.393, -0.02, 0.124), 0.02), ((0.391, 0.038, 0.135), 0.03), ((0.394, 0.073, 0.143), 0.03),
            ((0.388, 0.072, 0.141), 0.25)]
    j = Judge()
    assert [j.update([p], [g]) for p, g in pika] == [False] * 6 + [True]
    bottle = [((0.30, -0.05, 0.092), 0.05), ((0.30, -0.05, 0.119), 0.09), ((0.30, -0.06, 0.145), 0.01),
              ((0.31, -0.05, 0.10), 0.45)]
    j = Judge()
    assert not any(j.update([p], [g]) for p, g in bottle) and j.drops == 1
    # 전체 흐름: 모의 장치로 HTTP 통로를 거쳐 한 번 시도 → '넣음'으로 스스로 끝나고 시작 자세로 돌아온다
    import urllib.request
    global RUNS, SHOTS
    tmp = pathlib.Path("/tmp/claude-1000/s/247349193817/scratchpad/station1_test")
    RUNS, SHOTS = tmp / "runs.jsonl", tmp / "frames"
    st = Station(MockArm(), MockCamera(), MockDream(), log=lambda *a: None)
    st.dream.open = lambda: None
    srv = make_server(st, port=0)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"

    def call(path, body=None):
        req = urllib.request.Request(base + path, data=None if body is None else json.dumps(body).encode(),
                                     method="GET" if body is None else "POST")
        with urllib.request.urlopen(req, timeout=30) as r:
            return json.loads(r.read())

    assert call("/home", {})["state"] == "home"
    call("/start", {"prompt": "pick up the toy", "seconds": 30})
    for _ in range(300):
        s = call("/status")
        if s["state"] != "running":
            break
        time.sleep(0.05)
    assert s["run"]["result"] == "넣음" and s["state"] == "home", s
    assert urllib.request.urlopen(base + "/frame.jpg").read()[:2] == b"\xff\xd8"
    try:
        urllib.request.urlopen(urllib.request.Request(base + "/nope", data=b"{}", method="POST"))
        raise AssertionError("404 였어야 한다")
    except urllib.error.HTTPError as e:
        assert e.code == 404
    srv.shutdown()
    print("자가 검사 통과")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--mock", action="store_true", help="팔·카메라·모델 전부 모의")
    ap.add_argument("--mock-arm", action="store_true", help="팔·카메라만 모의, Dream API는 실제로 부른다")
    ap.add_argument("--port", type=int, default=API_PORT)
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    log = open(HERE / "run.log", "a")

    def say(*parts):
        line = " ".join(str(x) for x in parts)
        print(line, flush=True)
        log.write(f"{time.strftime('%H:%M:%S')} [station1] {line}\n")
        log.flush()

    mock_hw = a.mock or a.mock_arm
    arm = MockArm() if mock_hw else rd.open_arm()  # 실물은 영점 검사를 통과해야 모터가 켜진다
    cam = MockCamera() if mock_hw else RealSenseCamera()
    dream_client = MockDream() if a.mock else RealDream()
    if a.mock:
        dream_client.open = lambda: None
    st = Station(arm, cam, dream_client, log=say)
    srv = make_server(st, port=a.port)
    say(f"station1 준비: {'모의' if a.mock else '모의 팔 + 실제 API' if a.mock_arm else '실물'} | http://127.0.0.1:{a.port} | 팔은 앉은 자세에서 대기")
    say("Ctrl+C = 멈추고 앉은 자세로 내려가 토크를 끈다")
    # 백그라운드로 띄우면 셸이 SIGINT 무시를 물려준다. 정지 수단이 띄우는 방식에 따라 사라지지 않게 직접 받는다
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        say("멈춤 요청.")
    finally:
        srv.shutdown()
        st.shutdown()


if __name__ == "__main__":
    main()
