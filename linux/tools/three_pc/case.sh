#!/bin/bash
# 경우 하나의 측정: 주기, set_slots, 옮기기 3번, 리셋. 사용: case.sh <실행기 로그>
# 같은 폴더의 rates3.py 와 ab2.so(ab2.cpp 를 빌드한 것)를 쓴다. 횟수는 RUNS 로 바꾼다.
S=$(cd "$(dirname "$0")" && pwd); L=$(realpath "$1")
cd "$S/../../motion_runner"
source /opt/ros/jazzy/setup.bash; source ~/ros2_ws/install/setup.bash
state() { grep SCENE $L | tail -1 | python3 -c "
import sys,json
d=json.loads(sys.stdin.read().split(' ',1)[1]); f=d['frames']
print(' '.join(''.join({'blue':'b','white':'w',None:'-'}.get(f[k]['slots'][s],'?') for s in ('left','right')) if k in f else '??' for k in 'ABC'), 'missing', d.get('missing'))"; }
echo "[주기 쉬는 중] $(python3 $S/rates3.py 15)"
for i in $(seq ${RUNS:-3}); do
  t=$(date +%s.%N); r=$(timeout 60 python3 tests/set_slots.py "bw -- --" 2>&1 | tail -1); echo "[set_slots $i] $(echo "$(date +%s.%N) - $t" | bc | cut -c1-5)s $r"
  sleep 3; echo "   칸: $(state)"
  r=$(timeout 240 python3 tests/send_motion.py $S/ab2.so 2>&1 | tail -1); echo "[옮기기 $i] $r"
  sleep 8; echo "   칸: $(state)"
done
echo "[주기 옮긴 뒤] $(python3 $S/rates3.py 15)"
echo "[리셋] $(timeout 150 python3 tests/frames_test.py 1 0 2>&1 | tail -2 | tr '\n' ' ' | cut -c1-300)"
