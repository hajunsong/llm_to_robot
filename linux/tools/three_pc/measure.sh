#!/usr/bin/env bash
# 사용: measure.sh [초]  — 전송량, 실시간 비율, CPU, load. 영상은 구독하지 않는다(/clock 만).
D=${1:-20}
source /opt/ros/jazzy/setup.bash
# 망 장치 이름은 IF_WIRED, IF_WIRELESS 로 바꾼다 (기본값은 심PC 의 이름). 없는 장치는 0 으로 나온다
r(){ for i in ${IF_WIRED:-enp86s0} ${IF_WIRELESS:-wlo1}; do awk -v i="$i:" '$1==i{t=$10;x=$2} END{printf "%s %s ",t+0,x+0}' ${NETDEV:-/proc/net/dev}; done; }
MJ=$(pgrep -f 'mujoco_ros2_control.*ros2_control_node' | head -1)
PN=$(pgrep -f 'perception_node.py' | head -1)
cpu(){ [ -n "$1" ] && awk '{print $14+$15}' /proc/$1/stat || echo 0; }
a=($(r)); m0=$(cpu $MJ); p0=$(cpu $PN); t0=$(date +%s.%N)
python3 - $D <<'PY'
import rclpy,time,sys
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
rclpy.init(); n=Node('rtf_probe'); s=[]
n.create_subscription(Clock,'/clock',lambda m:s.append((time.time(),m.clock.sec+m.clock.nanosec*1e-9)),10)
t=time.time()
while time.time()-t<float(sys.argv[1]): rclpy.spin_once(n,timeout_sec=0.2)
print("realtime factor: %.3f"%((s[-1][1]-s[0][1])/(s[-1][0]-s[0][0])) if len(s)>2 else "realtime factor: no /clock")
PY
b=($(r)); m1=$(cpu $MJ); p1=$(cpu $PN); t1=$(date +%s.%N)
awk -v a0=${a[0]} -v a1=${a[1]} -v a2=${a[2]} -v a3=${a[3]} -v b0=${b[0]} -v b1=${b[1]} -v b2=${b[2]} -v b3=${b[3]} -v m0=$m0 -v m1=$m1 -v p0=$p0 -v p1=$p1 -v t0=$t0 -v t1=$t1 'BEGIN{dt=t1-t0; hz=100;
printf "wired tx %.2f MB/s rx %.2f MB/s | wireless tx %.2f MB/s rx %.2f MB/s\n",(b0-a0)/dt/1e6,(b1-a1)/dt/1e6,(b2-a2)/dt/1e6,(b3-a3)/dt/1e6;
printf "mujoco node cpu %.2f cores | perception node cpu %.2f cores\n",(m1-m0)/hz/dt,(p1-p0)/hz/dt}'
echo "load average: $(cut -d' ' -f1-3 /proc/loadavg)"
