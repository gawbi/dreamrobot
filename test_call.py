"""로봇 없이 Dream-1을 한 번 불러 본다. 검은 화면 9장과 0 자세를 보낸다. 팔은 움직이지 않는다."""
import base64
import time

import cv2
import numpy as np

import dream

black = base64.b64encode(cv2.imencode(".jpg", np.zeros((176, 320, 3), np.uint8))[1]).decode()
client = dream.DreamClient()  # 키는 ~/.dreamlabs/credentials 에서 읽는다
client.policy({"checkpoint": "dreamlabs/dream-1-beta"})
obs = {
    "state.right_arm": [0.0] * 6, "state.right_gripper": [1.0],
    "state.left_arm": [0.0] * 6, "state.left_gripper": [1.0],
    # 기본 모델은 손끝 자세도 읽는다. 시험이라 임의의 값(몸 앞 30cm, 회전 없음)을 넣는다.
    "state.right_eef_xyz": [0.3, -0.2, 0.2], "state.right_eef_rot6": [1, 0, 0, 0, 1, 0], "state.right_grip": [1.0],
    "state.left_eef_xyz": [0.3, 0.2, 0.2], "state.left_eef_rot6": [1, 0, 0, 0, 1, 0], "state.left_grip": [1.0],
    "prompt": "pick up the toy and put it in the yellow tray",
}
t = time.monotonic()
for i in range(9):  # 0.2초 간격 9장 = 모델이 보는 창 하나
    client.set_observation({f"video.{k}": black for k in ("overhead", "wrist_l", "wrist_r")}, obs, timestamp=t + i * 0.2)

for attempt in range(6):  # 모델이 깨어나는 중이면 기다렸다 다시
    try:
        t0 = time.monotonic()
        out = client.get_action()
        print(f"응답 {time.monotonic() - t0:.2f}초")
        break
    except dream.DreamError as e:
        wait = getattr(e, "retry_after_s", None)
        print("거절:", str(e)[:200])
        if not wait:
            raise
        time.sleep(wait)
else:
    raise SystemExit("모델이 깨어나지 않았다")

for k, v in out.items():
    a = np.asarray(v) if isinstance(v, (list, np.ndarray)) else None
    print(k, a.shape if a is not None and a.dtype != object else str(v)[:120])
