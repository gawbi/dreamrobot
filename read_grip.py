"""그리퍼 모터 각도만 읽는다. 모터는 켜지 않는다."""
import importlib.util, math, time, types
spec = importlib.util.spec_from_file_location("seeed_rebot", "downloads/seeed_rebot/seeed_rebot.py")
drv = importlib.util.module_from_spec(spec); spec.loader.exec_module(drv)
from run_dream import find_port
arm = drv.ReadOnlyArm(types.SimpleNamespace(can_channel=find_port()), "right")
try:
    vals = []
    for _ in range(15):
        for m in arm.dev.motors.values(): m.request_feedback()
        arm.dev.bus.poll_feedback_once(); time.sleep(0.05)
        st = arm.dev.motors["gripper"].get_state()
        if st is not None: vals.append(math.degrees(st.pos))
    print("그리퍼(도):", round(vals[-1], 1), "| 읽은 횟수", len(vals), "| 범위", round(min(vals), 1), "~", round(max(vals), 1))
finally:
    arm.close()
