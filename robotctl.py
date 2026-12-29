"""로봇 한 대를 명령 한 줄로 부린다. 팔이 무엇이든 같은 명령이다 (에이전트·음성·MCP가 모두 이걸 쓴다).

뒤에 서 있는 것은 둘 중 하나다. 둘 다 http://127.0.0.1:8091 에 같은 경로를 연다.
- station1.py: 우리 실행기 (reBot 한 팔). 끝 판정이 있어 '넣음'이면 스스로 멈춘다.
- dreamcli robot up --config configs/....yaml: 공식 상주 모드 (SO-101 한 팔·양팔, reBot 양팔). 끝 판정이 없어 시간이 되면 멈춘다.

    .venv/bin/python robotctl.py status
    .venv/bin/python robotctl.py home
    .venv/bin/python robotctl.py run "pick up the Pikachu plush toy and put it in the box on the left" --seconds 60
    .venv/bin/python robotctl.py stop
    .venv/bin/python robotctl.py look            지금 손목 화면을 저장하고 경로를 출력

출력은 언제나 JSON 한 줄이다. run 결과는 experiments/trials.jsonl 에도 쌓인다.
"""
import argparse
import base64
import json
import os
import pathlib
import sys
import time
import urllib.error
import urllib.request

HERE = pathlib.Path(__file__).parent
STATION = os.environ.get("ROBOT_STATION", "http://127.0.0.1:8091")
VIEW = os.environ.get("ROBOT_VIEW", "http://127.0.0.1:8093")  # 공식 실행기의 --view 페이지 (손목 화면을 여기서 얻는다)
TRIALS = HERE / "experiments/trials.jsonl"
SHOTS = HERE / "experiments/frames"
MAX_SECONDS = 180.0  # 한 번 시도의 상한. 에이전트가 더 크게 불러도 여기서 자른다


class RobotError(Exception):
    pass


def _call(path, body=None, base=None, timeout=30):
    req = urllib.request.Request((base or STATION) + path, method="GET" if body is None else "POST",
                                 data=None if body is None else json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            data = r.read()
            return data if r.headers.get("Content-Type", "").startswith("image/") else json.loads(data)
    except urllib.error.HTTPError as e:
        raise RobotError(f"{path}: HTTP {e.code} {e.read().decode(errors='replace')[:200]}") from None
    except urllib.error.URLError as e:
        raise RobotError(f"실행기가 없다 ({STATION}): station1.py 나 dreamcli robot up 을 먼저 띄운다 ({e.reason})") from None


def status():
    return _call("/status")


def home():
    return _brief(_call("/home", {}, timeout=120))


def stop():
    return _brief(_call("/stop", {}, timeout=30))


def set_prompt(prompt):
    return _brief(_call("/prompt", {"prompt": prompt}))


def _ours(s):
    return s.get("server") == "station1"


def _running(s):
    return "run" in str(s.get("state", "")).lower() and s.get("state") != "run_done"


def _brief(s):
    """상태에서 사람이 읽을 것만."""
    keys = ("server", "arm", "arms", "state", "prompt", "grip", "tcp", "chunks", "last_error", "run_elapsed_s")
    out = {k: s[k] for k in keys if k in s}
    if isinstance(s.get("run"), dict):
        out["run"] = {k: s["run"].get(k) for k in ("id", "result", "reason", "chunks", "elapsed_s", "lifted", "drops")}
    return out


def look(name=None):
    """지금 손목 화면 한 장을 저장하고 경로를 돌려준다."""
    SHOTS.mkdir(parents=True, exist_ok=True)
    path = SHOTS / f"{name or 'look_' + time.strftime('%m%d_%H%M%S')}.jpg"
    try:
        img = _call("/frame.jpg")  # station1
    except RobotError:
        img = _view_frame()  # 공식: --view 페이지의 마지막 왕복에서 손목 화면
    path.write_bytes(img)
    return str(path.relative_to(HERE))


def _view_frame():
    trips = _call("/trips", base=VIEW)
    items = trips.get("trips", trips) if isinstance(trips, dict) else trips
    if not items:
        raise RobotError("화면이 아직 없다: 공식 실행기는 한 번이라도 모델을 불러야 화면이 생긴다 (--view 로 띄웠는지 확인)")
    last = items[-1]
    n = last.get("n", last.get("id", len(items) - 1)) if isinstance(last, dict) else last
    frames = _call(f"/trip/{n}", base=VIEW).get("frames", {})
    for role in ("wrist_r", "wrist_l", "right", "left", "head", "top", "scene"):
        for k, v in frames.items():
            if role in k and v:
                return base64.b64decode(v[-1].split(",")[-1])
    raise RobotError(f"--view 왕복에 화면이 없다: {list(frames)}")


class OfficialJudge:
    """공식 실행기용 끝 판정: --view 페이지의 새 왕복마다 모델 출력(손끝 경로·그리퍼)을 팔별 Judge에 넣는다.

    shortcut: 왕복마다 앞 EXEC_ROWS줄을 실행했다고 가정한다(공식 실행기가 실제로 몇 줄 썼는지는 모른다).
    판정이 틀리면 시간 상한과 after 사진이 받쳐 준다.
    """

    def __init__(self):
        from station1 import Judge
        self.judges = {side: Judge() for side in ("right", "left")}
        self.seen = max([t["n"] for t in self._trips()] or [0])

    def _trips(self):
        try:
            return _call("/trips", base=VIEW)
        except RobotError:
            return []  # --view 없이 띄웠으면 판정 없이 시간으로만 끝난다

    def done(self):
        import numpy as np
        from run_dream import EXEC_ROWS
        for t in self._trips():
            if t["n"] <= self.seen:
                continue
            self.seen = t["n"]
            act = (_call(f"/trip/{t['n']}", base=VIEW).get("action") or {})
            keys = act.get("per_key", act) if isinstance(act, dict) else {}
            for side, judge in self.judges.items():
                xyz, grip = keys.get(f"action.{side}_eef_xyz"), keys.get(f"action.{side}_grip")
                if xyz is not None and grip is not None:
                    if judge.update(np.asarray(xyz, float)[:EXEC_ROWS], np.asarray(grip, float).reshape(-1)[:EXEC_ROWS]):
                        return side
        return None


def run(prompt, seconds=60.0):
    """한 번 시도: 시작 자세 → 지시문으로 움직임 → 끝(넣음/시간/멈춤) → 시작 자세 → 전후 사진. 결과 dict."""
    seconds = min(float(seconds), MAX_SECONDS)
    s = status()
    t0 = time.time()
    ours = _ours(s)
    before = None if ours else look(f"trial_{time.strftime('%m%d_%H%M%S')}_before")
    judge = None if ours else OfficialJudge()
    _call("/start", {"prompt": prompt, "seconds": seconds}, timeout=120)
    side = None
    while True:
        time.sleep(0.5)
        s = status()
        if not _running(s):
            break
        side = judge.done() if judge else None
        if side or time.time() - t0 > seconds + 5:  # 공식 실행기는 스스로 멈추지 않는다
            stop()
            s = status()
            break
    if ours:
        r = s.get("run") or {}
        result = {"result": r.get("result"), "reason": r.get("reason"), "chunks": r.get("chunks"),
                  "lifted": r.get("lifted"), "drops": r.get("drops"), "before": r.get("before"), "after": r.get("after")}
    else:
        home()
        result = {"result": "넣음" if side else "시간 끝",
                  "reason": f"{side} 팔이 들어 올려 옮긴 뒤 벌림 (모델 출력 기준)" if side else "끝 판정 없음: after 사진으로 판정",
                  "chunks": s.get("chunks"), "last_error": s.get("last_error"), "before": before,
                  "after": look(pathlib.Path(before).stem.replace("before", "after"))}
    result.update(prompt=prompt, seconds=round(time.time() - t0, 1), arm=s.get("arm", "official"),
                  when=time.strftime("%Y-%m-%d %H:%M:%S"))
    TRIALS.parent.mkdir(parents=True, exist_ok=True)
    with TRIALS.open("a") as f:
        f.write(json.dumps(result, ensure_ascii=False) + "\n")
    return result


def main():
    ap = argparse.ArgumentParser(description="로봇 한 대를 명령 한 줄로 부른다")
    ap.add_argument("cmd", choices=["status", "home", "run", "stop", "look", "prompt"])
    ap.add_argument("text", nargs="?", help="run/prompt 의 지시문 (영어 권장)")
    ap.add_argument("--seconds", type=float, default=60.0)
    a = ap.parse_args()
    try:
        if a.cmd in ("run", "prompt") and not a.text:
            raise RobotError(f"{a.cmd} 에는 지시문이 필요하다")
        out = {"status": lambda: _brief(status()), "home": home, "stop": stop, "look": lambda: {"photo": look()},
               "run": lambda: run(a.text, a.seconds), "prompt": lambda: set_prompt(a.text)}[a.cmd]()
        print(json.dumps(out, ensure_ascii=False))
    except RobotError as e:
        print(json.dumps({"error": str(e)}, ensure_ascii=False))
        sys.exit(1)


if __name__ == "__main__":
    main()
