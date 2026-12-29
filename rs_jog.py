"""B601-RS를 켜 둔 채 명령 파일(FIFO)로 조금씩 움직인다. Claude가 손목 화면을 보며 조종할 때 쓴다.

    .venv/bin/python rs_jog.py /tmp/.../jog.fifo     (앉은 자세에서 시작: 영점 검사)
명령 한 줄씩:  j 관절6개(도, DM 부호)  |  d 관절번호(0~5) 변화량(도)  |  g 0~1(0 닫힘)  |  r(읽기)  |  sit(앉고 힘 뺌, 끝)
한 번에 20도 넘게 가는 명령은 거부한다. 속도 10도/초. 손목 화면은 /dev/v4l/by-id Generic 카메라에서 찍어 jog_wrist.jpg로 남긴다.
"""
import os, sys, time

import cv2
import numpy as np

import run_dream as rd

fifo = sys.argv[1]
out = os.path.join(os.path.dirname(fifo), "jog_wrist.jpg")
if not os.path.exists(fifo):
    os.mkfifo(fifo)
cam = cv2.VideoCapture("/dev/v4l/by-id/usb-Generic_USB_Camera_200901010001-video-index0", cv2.CAP_V4L2)
cam.set(cv2.CAP_PROP_BUFFERSIZE, 1)
if os.environ.get("JOG_HERE"):  # 공중에서 다시 켤 때(직전 조종 프로그램이 붙잡아 둔 자리): 앉은 자세 검사를 건너뛴다
    rd.sit_check = lambda arm, deg: None
if os.environ.get("JOG_OPEN"):  # 그리퍼 벌림 한도(도)
    rd.RS_JAW_DEG = (0.0, -float(os.environ["JOG_OPEN"]))
arm = rd.open_arm()
grip = rd.reading(arm)[1]


def shot():
    for _ in range(4):
        ok, img = cam.read()
    if ok:
        cv2.imwrite(out, img)


def hold(q, g, s):
    for _ in range(int(s * rd.SEND_HZ)):
        arm.write(q, g); time.sleep(1 / rd.SEND_HZ)


def report(tag):
    q, g = rd.reading(arm)
    shot()
    print(tag, "관절(도)", np.degrees(q).round(1).tolist(), "그리퍼", round(g, 3), flush=True)


report("켬")
try:
    while True:
        with open(fifo) as f:
            for line in f:
                p = line.split()
                if not p:
                    continue
                try:
                    q, _ = rd.reading(arm)
                    if p[0] == "sit":
                        rd.move_to(arm, np.zeros(6), grip, deg_s=10); arm.torque_off(); print("앉음, 힘 뺌", flush=True); sys.exit(0)
                    if p[0] in ("j", "d"):
                        t = np.degrees(q).copy()
                        if p[0] == "j":
                            t = np.array([float(x) for x in p[1:7]])
                        else:
                            t[int(p[1])] += float(p[2])
                        lo = np.array([l for l, _ in rd.LIMITS_DEG]) + rd.MARGIN_DEG
                        hi = np.array([h for _, h in rd.LIMITS_DEG]) - rd.MARGIN_DEG
                        if np.abs(t - np.degrees(q)).max() > 20:
                            print("거부: 20도 넘게 움직임", flush=True); continue
                        if ((t < lo) | (t > hi)).any():
                            print("거부: 관절 한도 밖", t.round(1).tolist(), flush=True); continue
                        rd.move_to(arm, np.radians(t), grip, deg_s=10)
                    elif p[0] == "g":
                        grip = float(p[1]); hold(q, grip, 1.5)
                    report("됨 " + line.strip())
                except SystemExit:
                    raise
                except Exception as e:
                    print("오류:", e, flush=True)
finally:
    cam.release()
