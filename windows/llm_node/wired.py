"""ROS2 가 유선 주소로만 주고받게 한다. rclpy.init() 을 부르는 스크립트가 rclpy 보다 먼저 import 한다.

windows/fastdds_wired.xml 이 있으면 환경 변수 FASTRTPS_DEFAULT_PROFILES_FILE 에 그 경로를 준다 (이미 정해져 있으면 건드리지 않는다).
이 설정 없이 붙으면 다른 랜과 가상 어댑터의 주소도 알려서, 영상을 보내는 심PC 가 무선으로도 같은 양을 보내 전체가 느려진다.
파일은 PC 의 주소가 들어가 저장소에 올리지 않는다. windows/fastdds_wired.example.xml 을 복사해 주소를 고쳐 만든다.
변수 이름은 FASTRTPS_ 로 시작해야 한다. Jazzy 의 Fast DDS 2.14 는 FASTDDS_DEFAULT_PROFILES_FILE 을 읽지 않는다.
"""
import os
import sys
from pathlib import Path

NAME = "FASTRTPS_DEFAULT_PROFILES_FILE"
FILE = Path(__file__).resolve().parent.parent / "fastdds_wired.xml"

if NAME not in os.environ:
    if FILE.exists():
        os.environ[NAME] = str(FILE)
    else:
        print(f"경고: {FILE} 이 없어 ROS2 를 유선 주소에 묶지 않았습니다. 다른 PC 와 함께 쓰면 영상이 느려집니다 "
              "(windows/README.md 의 '유선 설정').", file=sys.stderr, flush=True)
