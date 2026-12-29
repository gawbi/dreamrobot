import cv2, numpy as np
c = cv2.VideoCapture("/dev/v4l/by-id/usb-SC_JOYTRON_HD20_202001010001-video-index0", cv2.CAP_V4L2)
for _ in range(6): ok, t = c.read()
c.release()
w = cv2.imread("jog_wrist.jpg")
cv2.imwrite("both.jpg", np.hstack([cv2.resize(w, (560, 420)), cv2.resize(t, (560, 420))]))
