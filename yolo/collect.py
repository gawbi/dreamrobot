"""탑뷰 리얼센스로 인형 사진을 모은다. 빈 책상과 비교해 상자를 자동으로 치므로 라벨링이 필요 없다.

    cd /home/ga/드림로봇 && .venv/bin/python yolo/collect.py      (셀은 꺼 둔다. 팔은 움직이지 않는다)

빈 책상 → 피카츄만 → 고양이만 순서. 인형을 놓고 손을 빼면 '삑' 하고 저장된다. 뒤집고 돌려 가며 20장쯤.
"""
import io
import json
import pathlib
import select
import subprocess
import sys
import time
import wave

import cv2
import numpy as np

HERE = pathlib.Path(__file__).parent
RAW = HERE / "raw"
AREA = (0.38, 0.20, 0.75, 0.80)  # 이 안에서만 인형을 찾는다 (화면 비율 x0, y0, x1, y1)
CLASSES = ("pikachu", "cat")


def find_toy(empty, img, min_px=1500, max_px=30000):
    """빈 책상과 달라진 덩어리 하나의 (상자, 마스크). 없거나 손이 들어와 있으면(너무 크거나 영역 끝에 닿음) None."""
    h, w = img.shape[:2]
    x0, y0, x1, y1 = int(AREA[0] * w), int(AREA[1] * h), int(AREA[2] * w), int(AREA[3] * h)
    lab = [cv2.cvtColor(cv2.GaussianBlur(i[y0:y1, x0:x1], (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32) for i in (empty, img)]
    m = (np.linalg.norm(lab[0] - lab[1], axis=2) > 28).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
    n, lb, st, _ = cv2.connectedComponentsWithStats(m)
    if n < 2:
        return None
    k = 1 + int(st[1:, cv2.CC_STAT_AREA].argmax())
    x, y, bw, bh, area = st[k]
    if not min_px <= area <= max_px or x == 0 or y == 0 or x + bw == x1 - x0 or y + bh == y1 - y0:
        return None
    mask = np.zeros((h, w), np.uint8)
    mask[y0:y1, x0:x1] = (lb == k) * 255
    return [int(x + x0), int(y + y0), int(x + x0 + bw), int(y + y0 + bh)], mask


def beep(hz=2000):
    t = np.arange(int(0.12 * 16000)) / 16000
    buf = io.BytesIO()
    with wave.open(buf, "wb") as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(16000)
        w.writeframes((np.sign(np.sin(2 * np.pi * hz * t)) * 6000).astype("<i2").tobytes())
    subprocess.run(["aplay", "-q", "-"], input=buf.getvalue(), check=False)


def main():
    sys.path.insert(0, str(HERE.parent))
    from station1 import RealSenseCamera
    cam = RealSenseCamera()
    out = RAW / time.strftime("%m%d_%H%M%S")  # 장소·조명이 바뀌면 새 묶음
    out.mkdir(parents=True)
    try:
        input("1) 인형을 모두 치우고 Enter (상자와 받침은 그대로): ")
        empty = np.median([cam.read() for _ in range(15)], axis=0).astype(np.uint8)
        cv2.imwrite(str(out / "empty.png"), empty)
        for i, cls in enumerate(CLASSES):
            input(f"{i + 2}) {cls} 하나만 놓고 Enter. 삑 소리마다 뒤집고 돌리고 옮긴다. 20장쯤 되면 다시 Enter: ")
            n, prev, saved = 0, None, None
            while not select.select([sys.stdin], [], [], 0)[0]:
                img = cam.read()
                if img is None:
                    continue
                small = cv2.resize(img, (320, 180)).astype(np.int16)
                still = prev is not None and (np.abs(small - prev).max(axis=2) > 25).mean() < 0.002
                new = saved is None or (np.abs(small - saved).max(axis=2) > 25).mean() > 0.004
                prev = small
                toy = find_toy(empty, img) if still and new else None
                if toy:
                    name = f"{cls}_{n:03d}"
                    cv2.imwrite(str(out / f"{name}.png"), img)
                    cv2.imwrite(str(out / f"{name}_mask.png"), toy[1])
                    (out / f"{name}.json").write_text(json.dumps({"cls": cls, "box": toy[0]}))
                    n, saved = n + 1, small
                    print(f"  {cls} {n}장", flush=True)
                    beep()
                time.sleep(0.25)
            sys.stdin.readline()
            print(f"  → {cls} {n}장 저장")
    finally:
        cam.close()
    print("끝:", out)


if __name__ == "__main__":
    main()
