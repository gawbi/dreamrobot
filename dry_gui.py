"""큐웬로봇 GUI가 팔을 붙잡고 있는 동안, 그 관절 값과 손목 화면으로 Dream-1을 부른다. 팔에는 아무것도 보내지 않는다.

인자: 지시문들. 지시문마다 세션을 새로 열어 첫 응답의 손끝 경로를 찍는다.
"""
import json, math, sys, time, urllib.request
import cv2, numpy as np
import dream
from dry_call import EMB, LEFT_REST, jpeg

GUI = "http://127.0.0.1:8765"
MOTORS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw", "wrist_roll")
PROMPTS = sys.argv[1:] or ["pick up the blue bottle with the black cap and put it in the yellow basket"]


def get(path):
    return urllib.request.urlopen(GUI + path, timeout=5).read()


m = json.loads(get("/state"))["measured"]
q = [math.radians(m[n]) for n in MOTORS]  # GUI 각도 = 모터 각도(도). 방향 계수가 모두 1이다
grip = float(np.clip((m["gripper"] - 15.0) / (-326.7 - 15.0), 0, 1))  # shortcut: 예시 로봇의 그리퍼 범위
print("오른팔(도):", [round(m[n], 1) for n in MOTORS], "그리퍼", round(grip, 2))
frames = []
for _ in range(9):
    img = cv2.imdecode(np.frombuffer(get("/frame.jpg"), np.uint8), cv2.IMREAD_COLOR); frames.append(jpeg(img)); time.sleep(0.2)
cv2.imwrite("last_wrist.jpg", img); print("화면", img.shape)
black = jpeg(np.zeros((360, 640, 3), np.uint8))
client = dream.DreamClient()
for p in PROMPTS:
    client.policy({"checkpoint": "dreamlabs/dream-1-beta", "embodiment": EMB,
                   "ik": {"arm": "seeed_faas", "head": "eef", "solve": "traj"}, "action_hz": 20})
    client.wait_for_ik(60)
    obs = {"state.right_arm": q, "state.left_arm": LEFT_REST, "state.right_grip": [grip], "state.left_grip": [1.0], "prompt": p}
    t = time.monotonic()
    for i, f in enumerate(frames):
        client.set_observation({"video.head": black, "video.wrist_l": black, "video.wrist_r": f}, obs, timestamp=t + i * 0.2)
    out = client.get_action(commanded={"q_r_chunk": q, "q_l_chunk": LEFT_REST})
    qr = np.asarray(out["q_r_chunk"]); xyz = np.asarray(out["per_key"]["action.right_eef_xyz"]); g = qr[:, 6]
    d = (xyz[-1] - xyz[0]) * 100
    print(f"{p[:50]:50s} | 손끝 처음 {xyz[0].round(2)} | 앞 {d[0]:+5.1f} 왼 {d[1]:+5.1f} 위 {d[2]:+5.1f} cm | 그리퍼 {g[0]:.2f}→{g[-1]:.2f} (최소 {g.min():.2f})")
    time.sleep(1)
