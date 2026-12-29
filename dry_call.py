"""모터를 켜지 않고 지금 장면으로 Dream-1을 부른다. 팔은 읽기만 한다. 손목 카메라만 진짜, 나머지는 검은 화면(A안).

모델이 낸 손끝 경로(48줄)를 찍어, 약통 쪽으로 가는지 본다. 인자: 지시문.
"""
import base64, importlib.util, math, sys, time, types
import cv2, numpy as np, pyrealsense2 as rs
import dream

from run_dream import find_port

PORT = find_port()
PROMPT = sys.argv[1] if len(sys.argv) > 1 else "pick up the blue bottle with the black cap and put it in the yellow basket"
LEFT_REST = [0.001, -0.0547, -0.0752, 0.0086, -0.0181, 0.0]  # 없는 왼팔: 패키지의 쉬는 자세로 세워 둔다
EMB = {"state": {"right_arm": [0, 6], "right_gripper": [6, 7], "left_arm": [7, 13], "left_gripper": [13, 14],
                 "right_eef_xyz": [14, 17], "right_eef_rot6": [17, 23], "right_grip": [23, 24],
                 "left_eef_xyz": [24, 27], "left_eef_rot6": [27, 33], "left_grip": [33, 34]},
       "action": {"right_eef_xyz": [0, 3], "right_eef_rot6": [3, 9], "right_grip": [9, 10], "left_eef_xyz": [10, 13],
                  "left_eef_rot6": [13, 19], "left_grip": [19, 20], "left_arm": [20, 26], "right_arm": [26, 32]},
       "video": {"head": "observation.images.top", "wrist_l": "observation.images.left", "wrist_r": "observation.images.right"},
       "head_camera": "head"}


def jpeg(bgr):
    return base64.b64encode(cv2.imencode(".jpg", cv2.resize(bgr, (640, 360), interpolation=cv2.INTER_AREA),
                                         [cv2.IMWRITE_JPEG_QUALITY, 85])[1]).decode()


def read_right_arm():
    """읽기 전용. 모터 각도(라디안) 6개와 그리퍼 각도(도)."""
    spec = importlib.util.spec_from_file_location("seeed_rebot", "downloads/seeed_rebot/seeed_rebot.py")
    drv = importlib.util.module_from_spec(spec); spec.loader.exec_module(drv)
    arm = drv.ReadOnlyArm(types.SimpleNamespace(can_channel=PORT), "right")
    try:
        pos = {}
        for _ in range(10):  # 한 번 물어서는 일부만 답한다
            for m in arm.dev.motors.values(): m.request_feedback()
            arm.dev.bus.poll_feedback_once(); time.sleep(0.05)
            pos.update({n: m.get_state().pos for n, m in arm.dev.motors.items() if m.get_state() is not None})
        assert len(pos) == 7, f"답한 모터 {len(pos)}/7"
        return [pos[n] for n in drv.MOTORS], math.degrees(pos["gripper"])
    finally:
        arm.close()


def main():
    q, grip_deg = read_right_arm()
    grip = float(np.clip((grip_deg - 15.0) / (-326.7 - 15.0), 0, 1))  # shortcut: 예시 로봇의 그리퍼 범위, 실물로 움직이기 전에 우리 것으로 잰다
    print("오른팔(도):", [round(math.degrees(x), 1) for x in q], "그리퍼", round(grip, 2))

    client = dream.DreamClient()
    client.policy({"checkpoint": "dreamlabs/dream-1-beta", "embodiment": EMB,
                   "ik": {"arm": "seeed_faas", "head": "eef", "solve": "traj"}, "action_hz": 20})
    client.wait_for_ik(60)
    black = jpeg(np.zeros((360, 640, 3), np.uint8))
    obs = {"state.right_arm": q, "state.left_arm": LEFT_REST, "state.right_grip": [grip], "state.left_grip": [1.0], "prompt": PROMPT}

    pipe = rs.pipeline(); cfg = rs.config(); cfg.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
    pipe.start(cfg)
    try:
        for _ in range(20): pipe.wait_for_frames()
        for i in range(9):  # 0.2초 간격 9장
            img = np.asanyarray(pipe.wait_for_frames().get_color_frame().get_data())
            client.set_observation({"video.head": black, "video.wrist_l": black, "video.wrist_r": jpeg(img)}, obs)
            time.sleep(0.2)
        cv2.imwrite("last_wrist.jpg", img)
    finally:
        pipe.stop()

    for _ in range(8):
        try:
            t0 = time.monotonic(); out = client.get_action(commanded={"q_r_chunk": q, "q_l_chunk": LEFT_REST})
            print(f"응답 {time.monotonic() - t0:.2f}초"); break
        except dream.DreamError as e:
            wait = getattr(e, "retry_after_s", None)
            print("거절:", str(e).splitlines()[-1][:200])
            if not wait: raise
            time.sleep(wait)

    qr = np.asarray(out["q_r_chunk"]); xyz = np.asarray(out["per_key"]["action.right_eef_xyz"]); g = qr[:, 6]
    np.save("last_chunk.npy", qr)
    print("지시문:", PROMPT)
    print("손끝 위치(m, x앞 y왼 z위) 처음:", xyz[0].round(3), "끝:", xyz[-1].round(3))
    print("2.4초 동안 이동(cm): 앞", round((xyz[-1, 0] - xyz[0, 0]) * 100, 1), "왼", round((xyz[-1, 1] - xyz[0, 1]) * 100, 1), "위", round((xyz[-1, 2] - xyz[0, 2]) * 100, 1))
    print("그리퍼(0닫힘 1열림) 처음", round(float(g[0]), 2), "끝", round(float(g[-1]), 2), "최대", round(float(g.max()), 2))
    print("관절 변화(도):", np.degrees(qr[-1, :6] - np.asarray(q)).round(1))
    print("관절 최고 속도(도/초):", (np.degrees(np.abs(np.diff(qr[:, :6], axis=0))).max(axis=0) * 20).round(1))


if __name__ == "__main__":
    main()
