# LLM to Robot

간단한 지시문(예: `A -> B`, `red -> green 1개만`)을 입력하면 로컬 LLM/VLM이 로봇 구동 프로그램을 만들고,
사용자가 그 프로그램을 실행해 두산 M1013을 움직이는 프로젝트입니다. 자세한 목표는 [docs/00_프로젝트_시작.md](docs/00_프로젝트_시작.md)에 있습니다.

## 구성

장비 두 대로 나눠서 돌립니다.

| 장비 | 역할 | 폴더 |
|---|---|---|
| 모델PC: Windows PC (RTX 4080 16GB) | LLM 추론(Ollama), 코드 생성·검사, so 빌드, GUI, ROS2 Jazzy | [windows/](windows/) |
| 심PC: Linux PC (RTX 4080 Laptop 12GB) | so 실행기(DRFL 로 로봇 연결), 물체 인식, 시뮬레이션(두산 에뮬레이터 + MuJoCo) | [linux/](linux/) |

```
모델PC: [지시문] → LLM → C++ 코드 → 검사·모의 실행 → so 빌드 → 사람 확인
                                                            │ ROS2
심PC:   로봇·그리퍼(지금은 시뮬레이션) ← 실행기가 so 실행 ←─┘
```

기본 예제는 마커가 붙은 틀 A·B·C 사이에서 원기둥을 옮기는 것이고, 큐브를 구멍에 넣는 예제는 부가 예제입니다. 심PC 가 띄운 장면에 따라 모델PC 가 스스로 맞춥니다.

지금 구현된 구성이고 시뮬레이션에서 확인했습니다. M1013 실기 연결은 보류 중입니다.
쓰는 방법은 심PC 쪽이 [linux/README.md](linux/README.md), GUI 쪽이 [windows/README.md](windows/README.md#gui-와-llm-node) 에 있습니다.

![구성도](docs/구성도.png)

실행기는 두산 C++ 라이브러리 DRFL 로 에뮬레이터에 직접 연결해 로봇을 움직이고 관절값을 읽습니다(2026-12-18 적용, [계획과 시험 결과](docs/03_DRFL_전환_계획.md)). 그전에는 로봇 명령이 `doosan-robot2` 를 거쳤습니다([예전 구성](docs/구성도_초안/17_구성도_doosan-robot2.png)).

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
| `doosan-robot2` 빌드, 에뮬레이터 실행 | Linux | 완료 |
| Linux에서 Windows LLM 서버 호출 확인 | Linux | 완료 |
| 수행 불가 지시를 거부하는 경로 추가 | Linux | 완료 |
| 모델 비교 과제를 공용 폴더 `eval/` 로 합치기 (69개) | 공동 | 완료 |
| 두 PC 에서 모델 측정 (과제 69개, 속도, VRAM, 이미지 호출) | 공동 | 완료 ([eval/README.md](eval/README.md)) |
| 기본 모델 확정 | 공동 | 완료: `qwen4:35b-a3b`, 생각 수준은 모델 기본값(high). 2026-12-14 사용자 결정 |
| 모델PC 에 ROS2 Jazzy 설치, `dsr_msgs2` 빌드 | Windows | 완료 ([windows/README.md](windows/README.md)) |
| 두 PC 사이 ROS2 확인 (Node 탐색, 영상, 관절 상태, 두산 조회 서비스) | 공동 | 완료 |
| 지시문 → C++ 코드 생성·검사, GUI | Windows | 완료 ([windows/README.md](windows/README.md)) |
| so 실행기, 손목 카메라 물체 인식 | Linux | 시뮬레이션에서 완료 ([linux/motion_runner/](linux/motion_runner/), [linux/perception/](linux/perception/)) |
| 모델PC 에서 so 를 빌드해 심PC 에서 실행 | 공동 | 시뮬레이션에서 완료 (2026-12-16) |
| M1013 실기 연결 | Linux | 보류. 사용자가 정할 때 시작 (2026-12-17) |
