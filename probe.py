"""모터를 켜지 않고: 연속 호출 응답 시간과, 지시문에 따라 손끝 방향이 달라지는지 본다."""
import time
import cv2, numpy as np, pyrealsense2 as rs
import dream
from dry_call import EMB, LEFT_REST, jpeg, read_right_arm

PROMPTS = ["pick up the blue bottle with the black cap and put it in the yellow basket",
           "pick up the blue bottle with the black cap and put it in the yellow basket",  # 같은 말 두 번: 흔들림 크기
           "move the gripper to the yellow basket",
           "open the gripper",
           "move the gripper up"]
q, grip_deg = read_right_arm()
grip = float(np.clip((grip_deg - 15.0) / (-326.7 - 15.0), 0, 1))
pipe = rs.pipeline(); cfg = rs.config(); cfg.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
pipe.start(cfg)
try:
    for _ in range(20): pipe.wait_for_frames()
    frames = []
    for _ in range(9):
        frames.append(jpeg(np.asanyarray(pipe.wait_for_frames().get_color_frame().get_data()))); time.sleep(0.2)
finally:
    pipe.stop()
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
    times = []
    for k in range(3):  # 같은 화면으로 세 번: 첫 번째는 세션을 여는 시간 포함
        t0 = time.monotonic(); out = client.get_action(commanded={"q_r_chunk": q, "q_l_chunk": LEFT_REST})
        times.append(round(time.monotonic() - t0, 2)); time.sleep(0.8)
        if k == 0:  # 비교는 세션의 첫 응답으로 한다. 같은 화면을 다시 보내면 모델이 이미 움직였다고 여긴다
            xyz = np.asarray(out["per_key"]["action.right_eef_xyz"]); g = np.asarray(out["q_r_chunk"])[:, 6]
    d = (xyz[-1] - xyz[0]) * 100
    print(f"{p[:48]:48s} | 응답 {times} | 앞 {d[0]:+5.1f} 왼 {d[1]:+5.1f} 위 {d[2]:+5.1f} cm | 그리퍼 {g[0]:.2f}→{g[-1]:.2f} (최대 {g.max():.2f})")
