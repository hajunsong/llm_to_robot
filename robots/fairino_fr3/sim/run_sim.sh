#!/usr/bin/env bash
# FAIRINO SimMachine(가상 제어기) 컨테이너를 띄운다. 이미지는 저장소에 없다 (README.md 의 "가상 제어기").
# 사용: run_sim.sh <포트를 열 이 PC 의 주소>      예: run_sim.sh <유선 주소>
# 주소를 꼭 준다. 0.0.0.0 으로는 열지 않는다 (제어기는 붙는 쪽을 가리지 않으므로 믿는 망에만 연다).
set -euo pipefail
IP=${1:?포트를 열 이 PC 의 주소를 주세요}
IMAGE=${FAIRINO_SIM_IMAGE:-fairino_simmachine:v4.0.2}
NAME=fairino-container
NET=fairino-net

if [ "$IP" = "0.0.0.0" ]; then echo "0.0.0.0 으로는 열지 않습니다" >&2; exit 1; fi
docker network inspect "$NET" >/dev/null 2>&1 || docker network create --subnet 192.168.58.0/24 "$NET"
if docker container inspect "$NAME" >/dev/null 2>&1; then
    exec docker start "$NAME"       # 이미 만든 것이 있으면 그대로 다시 켠다 (설정을 지우지 않는다)
fi
# 권한 없이 띄우면 FRController 가 15초쯤 뒤에 끝난다 (SIOCSIFADDR: Operation not permitted).
# 아래 셋을 함께 주면 돈다. 어느 하나만으로 되는지는 가리지 않았다. --privileged 는 쓰지 않는다
exec docker run -d --name "$NAME" -u root --net "$NET" --ip 192.168.58.2 \
    --cap-add NET_ADMIN --cap-add SYS_NICE --cap-add IPC_LOCK --ulimit rtprio=99 --ulimit memlock=-1 \
    -p "$IP:80:80" -p "$IP:8080:8080" -p "$IP:20003:20003" -p "$IP:20005:20005" \
    -p "$IP:20007:20007/udp" \
    "$IMAGE"
