#!/bin/bash
# 동작 코드(.cpp) 하나를 새 번호의 so 로 빌드하고 경로를 출력한다.
# 사용: build_motion.sh x.cpp [출력 폴더]   (INCLUDE_DIR 로 헤더 폴더를 바꿀 수 있다)
set -e
here=$(cd "$(dirname "$0")" && pwd)
out=${2:-$here/build/so}
INCLUDE_DIR=${INCLUDE_DIR:-$here/../../motion/include}
mkdir -p "$out"
last=$(ls "$out" | sed -nE 's/^motion_([0-9]+)\.so$/\1/p' | sort -n | tail -1)
so=$out/motion_$(printf %03d $((10#${last:-0} + 1))).so
# -z defs: motion() 을 정의하지 않은 코드를 빌드 오류로 잡는다
# 임시 이름으로 만든 뒤 바꿔서, 덜 만들어진 파일을 실행기가 읽지 않게 한다
g++ -std=c++17 -O1 -Wall -shared -fPIC -fvisibility=hidden -Wl,-z,defs -I"$INCLUDE_DIR" "$1" -o "$so.tmp" || { rm -f "$so.tmp"; exit 1; }
mv "$so.tmp" "$so"
echo "$so"
