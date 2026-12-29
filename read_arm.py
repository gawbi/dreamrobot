"""팔로워 암을 읽기 전용으로 연다. 모터는 하나도 켜지 않는다. 관절 값(도)과 방향·한계를 찍는다."""
import importlib.util
import pathlib
import types

from run_dream import find_port

PORT = find_port()
spec = importlib.util.spec_from_file_location("seeed_rebot", pathlib.Path(__file__).parent / "downloads/seeed_rebot/seeed_rebot.py")
drv = importlib.util.module_from_spec(spec)
spec.loader.exec_module(drv)

arm = drv.ReadOnlyArm(types.SimpleNamespace(can_channel=PORT), "right")
try:
    deg, _ = arm._degrees()
    print("관절(도):", {n: round(d, 1) for n, d in deg.items()})
    print("방향:", dict(arm.dev.config.joint_directions))
    print("한계:", {n: tuple(round(x, 1) for x in v) for n, v in arm.limits.items()})
finally:
    arm.close()
