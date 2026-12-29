# 사용: go.sh j1..j6 — 현재 자세에서 목표 관절(도)까지 14도씩 나눠 간다
O=$(cat out_path); P=/home/ga/드림로봇/.venv/bin/python
J(){ n=$(grep -c "^됨\|^거부\|^오류" $O); echo "$*" > jog.fifo; for i in $(seq 60); do [ $(grep -c "^됨\|^거부\|^오류" $O) -gt $n ] && break; sleep 0.5; done; grep "^됨\|^거부\|^오류" $O | tail -1; }
cur=$(grep "^됨\|^켬" $O | tail -1 | grep -o '\[.*\]' | tr -d '[],')
$P -c "
import numpy as np; a=np.array('$cur'.split(),float); b=np.array('$*'.split(),float); n=int(np.ceil(np.abs(b-a).max()/14)) or 1
[print(' '.join(f'{v:.1f}' for v in a+(b-a)*t)) for t in np.linspace(0,1,n+1)[1:]]" > go_path.txt
while read w; do r=$(J j $w); echo "$r"; case "$r" in 됨*) ;; *) break;; esac; done < go_path.txt
