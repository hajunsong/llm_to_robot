#!/bin/bash
# 화면의 한 영역을 30 fps 로 녹화하고 왼쪽 위에 이 PC 의 시계(시:분:초)를 겹쳐 넣는다.
# 쓰는 법: rec.sh X Y W H OUT.mkv   (W, H 는 짝수)
# 시작 시각(epoch 초)을 OUT 과 같은 이름의 .start 에 남긴다. 멈출 때는 gst-launch-1.0 에 SIGINT.
# 시계 모양은 환경 변수로 바꾼다. 기본값은 제어PC 에서 쓴 값이고, 심PC 에서는
#   CLOCK_FONT="Monospace Bold 8" CLOCK_XPAD=8 CLOCK_YPAD=4 CLOCK_AUTO_RESIZE=true 로 썼다.
X=$1; Y=$2; W=$3; H=$4; OUT=$5
date +%s.%N > "${OUT%.mkv}.start"
exec gst-launch-1.0 -e ximagesrc display-name=${REC_DISPLAY:-:0} use-damage=false show-pointer=false startx=$X starty=$Y endx=$((X+W-1)) endy=$((Y+H-1)) ! video/x-raw,framerate=30/1 ! videoconvert ! clockoverlay time-format="%H:%M:%S" halignment=left valignment=top font-desc="${CLOCK_FONT:-Monospace Bold 20}" shaded-background=true auto-resize=${CLOCK_AUTO_RESIZE:-false} xpad=${CLOCK_XPAD:-70} ypad=${CLOCK_YPAD:-8} ! videoconvert ! x264enc speed-preset=ultrafast tune=zerolatency pass=quant quantizer=18 key-int-max=30 ! matroskamux ! filesink location="$OUT"
