#!/bin/bash
# 실행기 기록에서 지금부터 나오는 줄만, SCENE 줄은 빼고 보여 준다. 쓰는 법: show_log.sh <실행기 기록 파일>
tail -n 0 -F "$1" | grep --line-buffered -v '^SCENE'
