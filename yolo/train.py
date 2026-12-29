"""collect.py 사진으로 YOLO를 학습하고 ../data/toys.onnx 로 내보낸다 (cell.py 쪽 파이썬에는 새 패키지가 필요 없게).

    cd /home/ga/드림로봇/yolo && nice -n 10 .venv/bin/python train.py [에폭 수]

실제 사진 + 인형을 오려 빈 책상에 돌려 붙인 합성 사진으로 학습하고, 따로 빼 둔 실제 사진으로만 평가한다.
"""
import json
import pathlib
import shutil
import sys

import cv2
import numpy as np

from collect import AREA, CLASSES, RAW

HERE = pathlib.Path(__file__).parent
DS = HERE / "dataset"


def paste(bg, img, mask, box, rng):
    """인형을 오려 돌리고 키워 배경에 붙인다. 붙인 상자를 돌려준다. 들어 올리면 카메라에 가까워지므로 키우는 쪽이 넓다."""
    x0, y0, x1, y1 = box
    s = int(np.hypot(x1 - x0, y1 - y0) * 2)
    M = cv2.getRotationMatrix2D(((x0 + x1) / 2, (y0 + y1) / 2), rng.uniform(0, 360), rng.uniform(0.8, 1.7))
    M[:, 2] += s / 2 - np.array([(x0 + x1) / 2, (y0 + y1) / 2])
    a = cv2.warpAffine(cv2.GaussianBlur(mask, (3, 3), 0), M, (s, s)).astype(np.float32) / 255
    toy = cv2.warpAffine(img, M, (s, s)).astype(np.float32) * rng.uniform(0.7, 1.25)
    if rng.random() < 0.5:  # 그리퍼가 가린 모습: 인형 가운데를 지나는 띠를 지운다
        line = np.zeros((s, s), np.uint8)
        d = rng.uniform(0, np.pi); c = s / 2 + rng.uniform(-0.12, 0.12, 2) * s
        end = c + np.array([np.cos(d), np.sin(d)]) * s
        cv2.line(line, tuple(int(v) for v in c), tuple(int(v) for v in end), 1, int(rng.uniform(0.08, 0.2) * s))
        toy[line > 0] = rng.uniform(20, 230, 3); a = np.maximum(a, line.astype(np.float32))
        vis = cv2.warpAffine(mask, M, (s, s)) * (line == 0)
    else:
        vis = cv2.warpAffine(mask, M, (s, s))
    ys, xs = np.nonzero(vis > 128)
    if len(xs) < 400:
        return None
    h, w = bg.shape[:2]
    ox = int(rng.uniform(AREA[0] * w, AREA[2] * w - s)) if AREA[2] * w - s > AREA[0] * w else int(AREA[0] * w)
    oy = int(rng.uniform(0, AREA[3] * h - s)) if AREA[3] * h - s > 0 else 0
    H, W = min(s, h - oy), min(s, w - ox)
    roi = bg[oy:oy + H, ox:ox + W].astype(np.float32)
    k = a[:H, :W, None]
    bg[oy:oy + H, ox:ox + W] = np.clip(roi * (1 - k) + toy[:H, :W] * k, 0, 255).astype(np.uint8)
    return [ox + xs.min(), oy + ys.min(), min(w, ox + xs.max() + 1), min(h, oy + ys.max() + 1)]


def write(split, name, img, labels):
    h, w = img.shape[:2]
    cv2.imwrite(str(DS / "images" / split / f"{name}.jpg"), img)
    (DS / "labels" / split / f"{name}.txt").write_text("".join(
        f"{CLASSES.index(c)} {(x0 + x1) / 2 / w:.6f} {(y0 + y1) / 2 / h:.6f} {(x1 - x0) / w:.6f} {(y1 - y0) / h:.6f}\n"
        for c, (x0, y0, x1, y1) in labels))


def build(n_synth=600, seed=0):
    rng = np.random.default_rng(seed)
    shutil.rmtree(DS, ignore_errors=True)
    for p in ("images", "labels"):
        for s in ("train", "val"):
            (DS / p / s).mkdir(parents=True)
    empties, shots = [], {"train": [], "val": []}
    for d in sorted(RAW.iterdir()):
        empties.append(cv2.imread(str(d / "empty.png")))
        for cls in CLASSES:
            for i, j in enumerate(sorted(d.glob(f"{cls}_*.json"))):
                r = json.loads(j.read_text())
                split = "val" if i % 5 == 2 else "train"  # 다섯 장에 한 장은 학습에 쓰지 않고 평가용
                img, mask = cv2.imread(str(j.with_suffix(".png"))), cv2.imread(str(j.with_name(j.stem + "_mask.png")), 0)
                shots[split].append((cls, img, mask, r["box"]))
                write(split, f"{d.name}_{j.stem}", img, [(cls, r["box"])])
    print("실제 사진", {k: len(v) for k, v in shots.items()})
    if not shots["train"] or not shots["val"]:
        raise SystemExit("사진이 모자란다: collect.py로 종류마다 5장 이상")
    for e, img in enumerate(empties):
        write("train", f"empty_{e}", img, [])
    for k in range(n_synth):
        bg, labels = empties[rng.integers(len(empties))].copy(), []
        for _ in range(rng.integers(1, 3)):
            cls, img, mask, box = shots["train"][rng.integers(len(shots["train"]))]
            b = paste(bg, img, mask, box, rng)
            if b and all(b[2] <= o[0] or b[0] >= o[2] or b[3] <= o[1] or b[1] >= o[3] for _, o in labels):
                labels.append((cls, b))
            elif b:
                break  # 겹쳐서 앞 인형을 덮었다: 이 사진은 버린다
        else:
            write("train", f"synth_{k:04d}", bg, labels)
    (DS / "data.yaml").write_text(f"path: {DS}\ntrain: images/train\nval: images/val\nnames: {dict(enumerate(CLASSES))}\n")


def main():
    import torch
    from ultralytics import YOLO
    torch.set_num_threads(4)
    build()
    m = YOLO("yolo11n.pt")
    m.train(data=str(DS / "data.yaml"), epochs=int(sys.argv[1]) if len(sys.argv) > 1 else 40, imgsz=640, batch=16, workers=4,
            degrees=0, hsv_h=0.005, project=str(HERE / "runs"), name="toys", exist_ok=True, verbose=False, plots=False)  # 색이 단서다: 색상은 거의 흔들지 않는다
    best = YOLO(str(HERE / "runs/toys/weights/best.pt"))
    r = best.val(data=str(DS / "data.yaml"), imgsz=640, verbose=False, plots=False)
    print(f"평가(학습에 안 쓴 실제 사진): mAP50 {r.box.map50:.3f}, 정밀도 {r.box.mp:.3f}, 재현율 {r.box.mr:.3f}")
    shutil.copy(best.export(format="onnx", imgsz=640, opset=12), HERE.parent / "data/toys.onnx")
    print("저장:", HERE.parent / "data/toys.onnx")


if __name__ == "__main__":
    main()
