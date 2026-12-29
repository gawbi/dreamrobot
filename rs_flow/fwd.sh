# 사용: fwd.sh 앞으로(m) 위로(m) — 팔이 향한 방향으로 손끝을 옮긴다. 15도씩 나눠 간다
FW=$1; UP=$2; O=$(cat out_path); P=/home/ga/드림로봇/.venv/bin/python
J(){ n=$(grep -c "^됨\|^거부\|^오류" $O); echo "$*" > jog.fifo; for i in $(seq 60); do [ $(grep -c "^됨\|^거부\|^오류" $O) -gt $n ] && break; sleep 0.5; done; grep "^됨\|^거부\|^오류" $O | tail -1; }
cur=$(grep "^됨" $O | tail -1 | grep -o '\[.*\]' | tr -d '[],'); set -- $cur
read x y z <<< $($P -c "from fk import tip; p,_=tip([$1,$2,$3,$4,$5,$6]); print(*p.round(4))")
read tx ty tz <<< $(python3 -c "
import math; r=math.hypot($x,$y)+$FW; a=math.radians($1); print(r*math.cos(a), r*math.sin(a), $z+$UP)")
q=$($P ik.py $tx $ty $tz 90 $1 $5 $6 $2 $3 $4 | cut -d'|' -f1)
echo "목표 $q"
$P -c "
import numpy as np; a=np.array([$1,$2,$3,$4,$5,$6]); b=np.array([float(v) for v in '$q'.split()]); n=int(np.ceil(np.abs(b-a).max()/15)) or 1
[print(' '.join(f'{v:.1f}' for v in a+(b-a)*t)) for t in np.linspace(0,1,n+1)[1:]]" > fwd_path.txt
while read w; do J j $w; done < fwd_path.txt
