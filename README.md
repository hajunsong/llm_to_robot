# LLM to Robot

간단한 지시문(예: `A -> B`, `red -> green 1개만`)을 입력하면 로컬 LLM/VLM이 로봇 구동 프로그램을 만들고,
사용자가 그 프로그램을 실행해 두산 M1013을 움직이는 프로젝트입니다. 자세한 목표는 [docs/00_프로젝트_시작.md](docs/00_프로젝트_시작.md)에 있습니다.

## 구성

장비 세 대로 나눠서 돌립니다(2026-12-22 부터). 세 PC 는 유선 랜 하나에 묶여 있고 ROS2 Jazzy 를 씁니다.

| 장비 | 역할 | 폴더 |
|---|---|---|
| 모델PC: Windows PC (RTX 4080 16GB) | LLM 추론(Ollama), 코드 생성·검사, so 빌드, GUI | [windows/](windows/) |
| 제어PC: Linux PC (RTX 4080 Laptop 12GB) | so 실행기(DRFL 로 로봇 연결) | [linux/](linux/) |
| 심PC: Linux PC (Intel NUC, 내장 그래픽) | 시뮬레이션(두산 에뮬레이터 + MuJoCo), 물체 인식 | [linux/](linux/) |

```
모델PC: [지시문] → LLM → C++ 코드 → 검사·모의 실행 → so 빌드 → 사람 확인
                                                            │ ROS2
제어PC: 실행기가 so 실행 ←──────────────────────────────────┘
          │ DRFL (이동 명령, 관절값)     ↑ ROS2 (물체 위치, 칸 상태)
심PC:   두산 에뮬레이터 · MuJoCo(카메라, 그리퍼) → 인식 Node
```

- **2026-12-22 이전에는 PC 가 두 대였습니다.** 그때의 문서, 초안 그림, 날짜가 붙은 결과 기록에 나오는 "심PC" 는 지금의 제어PC(실행기, 인식, 시뮬레이션을 모두 돌리던 Linux PC)입니다.
- 인식 Node 는 심PC 에서 돕니다(2026-12-23 결정). 카메라 영상이 PC 안에서만 돌고 결과만 제어PC 로 갑니다. ROS2 토픽만 주고받으므로 다른 PC 로 옮길 수 있고, 구성도에는 그 뜻으로 상자를 따로 그렸습니다. 제어PC 에 둔 경우도 옮기기 시간이 같았습니다(A → B 2개에 79초).
- 기본 예제는 마커가 붙은 틀 A·B·C 사이에서 원기둥을 옮기는 것이고, 큐브를 구멍에 넣는 예제는 부가 예제입니다. 심PC 와 제어PC 가 띄운 장면에 따라 모델PC 가 스스로 맞춥니다.

지금 구현된 구성이고 시뮬레이션에서 확인했습니다. M1013 실기 연결은 보류 중입니다.

![구성도](docs/구성도.png)

실행기는 두산 C++ 라이브러리 DRFL 로 에뮬레이터에 직접 연결해 로봇을 움직이고 관절값을 읽습니다(2026-12-18 적용, [계획과 시험 결과](docs/03_DRFL_전환_계획.md)). PC 를 나눈 뒤에는 실행기를 시작할 때 `--drfl-host` 에 심PC 의 주소를 주고, 실제 로봇에서는 같은 자리에 로봇 컨트롤러의 주소가 옵니다.

로봇을 FAIRINO 로 바꿔 보며 로봇에 매인 것을 묶음 하나로 모으는 작업은 브랜치 `fr10` 에서 합니다([계획](docs/05_로봇_묶음과_FAIRINO_적용.md), 2026-12-23 시작). 이 브랜치에서는 로봇마다 다른 코드와 값(생성기, 규칙, 실행기에 빌드해 넣는 부분, 시뮬레이션 런치)이 [robots/](robots/) 아래 로봇별 폴더에 있습니다: 두산 M1013 은 `robots/doosan_m1013/`, FAIRINO FR3 는 `robots/fairino_fr3/`. 구성과 이름 규칙은 [robots/README.md](robots/README.md)에 있습니다.

### 띄우는 순서

아래 순서로 띄웁니다. 명령은 Linux 두 대가 [linux/README.md](linux/README.md), 모델PC 가 [windows/README.md](windows/README.md#gui-와-llm-node) 에 있습니다. 심PC 를 처음 설치하는 방법도 [linux/README.md](linux/README.md#설치) 에 있습니다.

| 순서 | PC | 띄우는 것 | 준비된 것을 아는 법 |
|---|---|---|---|
| 1 | 심PC | 두산 에뮬레이터 (Docker) | 12345 포트가 열림 |
| 2 | 심PC | MuJoCo (`emulator:=false`) | MuJoCo 창이 뜨고 카메라 토픽이 나옴 |
| 3 | 심PC | 인식 Node | `/perception/frames` 가 나옴 |
| 4 | 제어PC | 실행기 (`--drfl-host <SIM_PC_IP>`) | 로봇이 관찰 자세로 가고 기록에 READY |
| 5 | 모델PC | GUI (`llm_node\gui.bat`) | 아래쪽에 "제어PC 연결됨 (가상 로봇)" |

- 재부팅하면 1~4 를 모두 다시 띄웁니다. 자동 시작은 설정하지 않았습니다.
- 심PC 의 MuJoCo 를 다시 띄우면 제어PC 의 실행기도 다시 띄웁니다(다시 띄우지 않아도 되는지는 시험하지 않았습니다).
- 장면을 바꿀 때는 2, 3, 4 에 같은 장면 이름을 줍니다.

### 유선 설정 (세 PC 모두)

세 PC 의 ROS2(Fast DDS)를 유선 주소에만 묶고, 서로의 주소를 직접 적어 둡니다. 본보기는 [windows/fastdds_wired.example.xml](windows/fastdds_wired.example.xml), [linux/fastdds_wired.example.xml](linux/fastdds_wired.example.xml) 이고, 주소를 채운 파일은 저장소에 올리지 않습니다.

- 환경 변수 `FASTRTPS_DEFAULT_PROFILES_FILE` 에 설정 파일의 경로를 줍니다. **이름이 `FASTRTPS_` 로 시작해야 합니다.** Jazzy 의 Fast DDS 2.14 는 `FASTDDS_DEFAULT_PROFILES_FILE` 을 읽지 않고 오류도 내지 않습니다.
- ROS2 를 쓰는 프로그램은 모두 이 설정으로 띄웁니다. 시험 스크립트와 `ros2` 명령도 같습니다(`ros2 node list` 처럼 `--no-daemon` 을 받는 명령은 그 옵션으로). 모델PC 의 `llm_node` 스크립트는 `windows/fastdds_wired.xml` 이 있으면 스스로 씁니다.
- 묶지 않은 PC 가 하나라도 있으면 전체가 느려집니다. 그 PC 가 무선이나 다른 망의 주소도 알려서, 심PC 가 같은 영상을 그 주소로도 보내기 때문입니다.
- 주소를 직접 적지 않으면(`initialPeersList`) 모델PC 가 붙어 있는 동안 제어PC 에서 새로 띄운 프로그램이 심PC 의 Node 를 찾지 못했습니다. 먼저 떠 있던 프로그램은 정상이었고, 원인은 가리지 못했습니다.

2026-12-23 에 틀 장면에서 잰 값입니다. 제어PC 와 심PC 의 값은 그 PC 에서, 모델PC 의 값은 모델PC 에서 쟀습니다.

| 항목 | 제어PC 가 묶이지 않았을 때 | 세 PC 를 모두 묶은 뒤 |
|---|---|---|
| 심PC 의 무선 송신 | 17~20 MB/s | 0 |
| 심PC 의 유선 송신 | 17~19 MB/s | 52~55 MB/s (모델PC 의 GUI 가 붙으면 60~65) |
| 카메라 토픽 (심PC 에서 구독) | 1.7~1.9 Hz | 5.0 Hz |
| `/dsr01/mj/joint_states` | 62 Hz | 97~98 Hz |

| 모델PC 가 붙어 있는 동안 제어PC 에서 새로 띄운 프로그램 | 심PC 의 Node 를 찾은 횟수 |
|---|---|
| 주소를 적기 전 | 0/8 |
| 주소를 적은 뒤 | 8/8 |

- 모델PC 의 GUI 가 받는 카메라 영상은 4.1~4.4 Hz, 관절 상태는 96~100 Hz 였습니다(6분 동안 끊김 없음).
- 위 값은 인식 Node 를 제어PC 에 두고 잰 것입니다. 이때 A → B 옮기기(2개)는 79.2~79.4초였고, GUI 로 보낸 "A -> B" 도 리셋부터 실행까지 끝났습니다.
- 그 뒤 인식 Node 를 심PC 로 옮긴 지금 구성에서도 같았습니다. 제어PC 에서 보낸 A → B 옮기기는 79.1초에 끝났고 리셋도 통과했으며, GUI 로 보낸 "A -> B" 도 리셋부터 실행까지 끝났습니다. 인식 결과는 10.0 Hz, 관절 상태는 100 Hz 로 제어PC 에 들어왔습니다.
- 인식 Node 가 심PC 에 있으면 영상이 심PC 안에서만 돌아, 다른 PC 가 영상을 받지 않는 동안 심PC 의 유선 송신은 0.15~0.23 MB/s 였습니다(인식 Node 가 제어PC 에 있을 때는 약 54 MB/s). 모델PC 의 GUI 가 붙어 영상을 받는 동안에는 약 31 MB/s 였고(인식 Node 가 제어PC 에 있을 때는 60~65 MB/s), 무선 송신은 계속 0 이었습니다.

여기까지 오는 동안의 초안은 [docs/구성도_초안/](docs/구성도_초안/) 에 있습니다. LLM 이 스킬 이름만 나열하던 처음 방식은 `linux/llm`, `linux/robot` 에 남아 있고 모델 비교([eval/](eval/))에 씁니다.

## 작업 규칙 (충돌 방지)

Windows 세션과 Linux 세션이 같은 저장소의 `main` 브랜치에 함께 올립니다.

1. **자기 폴더만 고칩니다.** Windows 세션은 `windows/`, Linux 세션은 `linux/`만 수정합니다. 모델 비교용 [eval/](eval/) 은 공용 폴더라 양쪽이 함께 씁니다(2번 규칙을 따릅니다).
2. **공용 파일은 먼저 알립니다.** `README.md`, `docs/`, `eval/`, `.gitignore`를 고칠 때는 상대 세션에 먼저 메시지를 보내고, 한 번에 한쪽만 고칩니다.
3. **올리기 전에 항상 받습니다.** `git pull --rebase origin main` 후에 `git push` 합니다. 강제 푸시(`--force`)는 하지 않습니다.
4. **작게 자주 올립니다.** 커밋 메시지 앞에 `[windows]`, `[linux]`, `[docs]` 가운데 하나를 붙입니다.
5. **공개 저장소입니다.** 제조사 매뉴얼, 대용량 파일, 비밀번호·토큰, 실제 IP 주소는 올리지 않습니다. IP는 `<WINDOWS_IP>`처럼 자리표시자로 적습니다.
6. 상대에게 넘길 파일은 자기 폴더에 올리고 경로를 메시지로 알립니다.

## 진행 상태

| 항목 | 담당 | 상태 |
|---|---|---|
| Ollama 설치, LAN 접속 설정 | Windows | 완료 |
| 모델 내려받기와 추론 시험 (`gemma3:12b`, `qwen2.5-coder:14b`, `qwen4:35b-a3b`, `qwen3:8b`) | Windows | 완료 |
| Ubuntu 24.04 확인, ROS 2 Jazzy 설치 | Linux | 완료 |
| `doosan-robot2` 빌드(에뮬레이터 실행, 로봇 모델, DRFL 라이브러리에 씀), 에뮬레이터 실행 | Linux | 완료 |
| Linux에서 Windows LLM 서버 호출 확인 | Linux | 완료 |
| 수행 불가 지시를 거부하는 경로 추가 | Linux | 완료 |
| 모델 비교 과제를 공용 폴더 `eval/` 로 합치기 (69개) | 공동 | 완료 |
| 두 PC 에서 모델 측정 (과제 69개, 속도, VRAM, 이미지 호출) | 공동 | 완료 ([eval/README.md](eval/README.md)) |
| 기본 모델 확정 | 공동 | 완료: `qwen4:35b-a3b`, 생각 수준은 모델 기본값(high). 2026-12-14 사용자 결정 |
| 모델PC 에 ROS2 Jazzy 설치 | Windows | 완료 ([windows/README.md](windows/README.md)) |
| 두 PC 사이 ROS2 확인 (Node 탐색, 영상, 관절 상태, 두산 조회 서비스) | 공동 | 완료 |
| 지시문 → C++ 코드 생성·검사, GUI | Windows | 완료 ([windows/README.md](windows/README.md)) |
| so 실행기, 손목 카메라 물체 인식 | Linux | 시뮬레이션에서 완료 ([linux/motion_runner/](linux/motion_runner/), [linux/perception/](linux/perception/)) |
| 모델PC 에서 so 를 빌드해 제어PC 에서 실행 | 공동 | 시뮬레이션에서 완료 (2026-12-16) |
| PC 를 3대로 나누기 (모델PC, 제어PC, 심PC), ROS2 유선 설정 | 공동 | 시뮬레이션에서 완료 (2026-12-23) |
| M1013 실기 연결 | Linux | 보류. 사용자가 정할 때 시작 (2026-12-17) |
