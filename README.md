# LLM to Robot

간단한 지시문(예: `pick red cube`, `place blue hole`)을 입력하면 로컬 LLM/VLM이 로봇 구동 프로그램을 만들고,
사용자가 그 프로그램을 실행해 두산 M1013을 움직이는 프로젝트입니다. 자세한 목표는 [docs/00_프로젝트_시작.md](docs/00_프로젝트_시작.md)에 있습니다.

## 구성

장비 두 대로 나눠서 돌립니다.

| 장비 | 역할 | 폴더 |
|---|---|---|
| 모델PC: Windows PC (RTX 4080 16GB) | LLM/VLM 추론 서버 (Ollama), ROS2 Jazzy | [windows/](windows/) |
| 심PC: Linux PC (RTX 4080 Laptop 12GB) | ROS2, `doosan-robot2`, 에뮬레이터, M1013 실기 연결 | [linux/](linux/) |

```
[지시문] → Linux 앱 → (HTTP) → Windows LLM/VLM → 생성된 프로그램
        → Linux에서 검토·실행 → ROS2 / 에뮬레이터 → (검증 후) M1013 실기
```

위 흐름은 지금 구현된 것입니다. 목표 구성은 모델PC 의 LLM Node 가 심PC 의 Robot·Gripper·Camera Node 와 ROS2 로 직접 통신하는 형태이고, [docs/목표_구성도_ROS2.png](docs/목표_구성도_ROS2.png) 에 그려 두었습니다(아직 만들지 않음).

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
| 두 PC 사이 ROS2 확인 (Node 탐색, 영상, 관절 상태, 두산 조회 서비스) | 공동 | 완료. 모델PC 에서 보내는 동작 명령은 확인 전 (사용자 허용 필요) |
| M1013 실기 연결 | Linux | 시작 전 (사용자 허용 필요) |
