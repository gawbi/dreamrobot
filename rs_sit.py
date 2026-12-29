"""B601-RS를 지금 자리에서 붙잡은 뒤 앉은 자세(관절 0)로 15도/초로 내리고 힘을 뺀다. 셀 서버가 죽어 팔이 공중에 있을 때 쓴다."""
import numpy as np

import run_dream as rd

rd.sit_check = lambda arm, deg: None  # 공중에서 여는 것이므로 앉은 자세 검사를 건너뛴다
arm = rd.open_arm()
q, g = rd.reading(arm)
print("지금:", np.degrees(q).round(1), flush=True)
rd.move_to(arm, np.zeros(6), g)
print("앉음:", np.degrees(rd.reading(arm)[0]).round(1), flush=True)
arm.torque_off()
print("힘 뺌")
