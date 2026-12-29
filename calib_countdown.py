"""SO-101 보정을 혼자 하기 위한 래퍼.

lerobot-calibrate와 같은 인자를 받는다. "가운데 자세에서 Enter" 단계만
카운트다운으로 바꿔서, 두 손으로 팔을 가운데 자세로 잡고 있으면 저절로 넘어간다.
범위 기록 단계의 Enter는 그대로 직접 누른다.
"""
import builtins
import sys
import time

from lerobot.scripts.lerobot_calibrate import main

SECONDS = int(__import__("os").environ.get("CALIB_COUNTDOWN", "10"))
_input = builtins.input


def _input_countdown(prompt=""):
    if "middle of its range" not in prompt:
        return _input(prompt)
    print("\n>>> Enter를 누르면 카운트다운 시작. 그다음 두 손으로 팔을 가운데 자세로 잡고 기다리세요.")
    _input()
    for s in range(SECONDS, 0, -1):
        print(f"\a  {s}초 뒤 지금 자세를 가운데로 기록...", flush=True)
        time.sleep(1)
    print(">>> 기록함. 이제 관절을 하나씩 끝에서 끝까지 돌리고 (손목 회전은 안 해도 됨) Enter.")
    return ""


builtins.input = _input_countdown

if __name__ == "__main__":
    sys.exit(main())
