# Windows: LLM 추론과 LLM Node

이 PC 를 모델PC, 실행기가 도는 Linux PC 를 제어PC, 시뮬레이션이 도는 Linux PC 를 심PC 라고 부릅니다. 모델PC 는 Ollama 로 LLM 을 돌리고, LLM Node 와 GUI([llm_node/](llm_node/))가 지시문으로 만든 동작을 ROS2 로 제어PC 의 실행기에 보냅니다. 전체 구성은 [../docs/구성도.png](../docs/구성도.png) 에 있습니다.

2026-12-22 에 Linux PC 를 두 대로 나눴습니다. 그 전의 날짜가 붙은 기록(아래 2026-12-15 ~ 12-17 의 측정)에 나오는 "심PC" 는 실행기, 인식, 시뮬레이션을 모두 돌리던 PC 로, 지금의 제어PC 입니다.

## 현재 설정

| 항목 | 값 |
|---|---|
| Ollama | 0.40.21 (winget `Ollama.Ollama`) |
| 접속 주소 | `http://<WINDOWS_IP>:11434` |
| 환경 변수 | `OLLAMA_HOST=0.0.0.0:11434` (사용자 변수) |
| 방화벽 | `ollama.exe` 인바운드 허용, 원격 주소는 사내 LAN 대역 `/24`로 제한 |
| 기본 모델 | `qwen4:35b-a3b`, 생각(thinking) 수준은 모델 기본값(high). 2026-12-14 사용자 결정 |
| 받아 둔 다른 모델 | `gemma3:12b`, `qwen2.5-coder:14b`, `qwen3:8b` (비교용) |
| ROS2 | Jazzy (2026-01-28 Windows 바이너리), 저장소 아래 `pixi_ws/` |
| 크로스 컴파일러 | Zig 0.17.1, 저장소 아래 `cross_ws/`. 생성된 C++ 를 제어PC 용 so 로 빌드 |
| ROS2 유선 설정 | `fastdds_wired.xml` (아래 "유선 설정"). 주소가 들어가 저장소에는 올리지 않음 |

## GUI 와 LLM Node

`llm_node\gui.bat` 을 더블클릭하면 GUI 가 열립니다. 심PC 에 시뮬레이션과 인식 Node, 제어PC 에 실행기가 떠 있어야 로봇을 움직일 수 있습니다(띄우는 순서는 [../README.md](../README.md#띄우는-순서), 명령은 [../linux/README.md](../linux/README.md)). GUI 는 다른 두 PC 가 뜬 뒤 마지막에 엽니다.

1. 지시문을 넣고 **코드 만들기**를 누릅니다. LLM 이 코드를 쓰고 검사, 모의 실행, so 빌드까지 합니다. 로봇은 움직이지 않습니다.
2. 생성된 코드와 "집어서 놓은 것"이 지시와 맞는지 봅니다. 오른쪽 "모의 실행" 칸에 함수 찾기가 고른 함수, 시도마다의 결과, 모의 실행의 호출이 나옵니다.
3. **로봇 실행**을 누르면 so 가 제어PC 로 가고 로봇이 움직입니다.

| 버튼 | 하는 일 |
|---|---|
| 정지 | 실행 중인 코드와 로봇 이동을 모두 멈춤 |
| 리셋 | 장면의 물체를 무작위 위치로 옮김. 로봇은 그리퍼를 열고 관찰 자세로 감 |
| 관찰 자세로 지정 / 이동 | 물체를 찾을 때의 자세를 지금 자세로 바꿈 / 그 자세로 감. 값은 제어PC 실행기가 저장함 |
| 조그 모드 | 누르는 동안 로봇이나 그리퍼가 움직임. 높이 제한이 없으니 테이블에 주의 |

- GUI 의 코드는 DRFL 생성기(`generate_doosan.py`)가 만듭니다(2026-12-21 교체, 예전 생성기와 고르는 스위치는 없음). 두산 DRFL 함수를 그대로 쓴 C++ 이고, 허용한 함수와 인자 규칙은 `robots/doosan_m1013/rules.yaml` 에 있습니다. 계획과 평가 결과는 [../docs/04_매뉴얼_기반_DRFL_코드_생성_계획.md](../docs/04_매뉴얼_기반_DRFL_코드_생성_계획.md)에 있습니다.
  - 옮기기 말고도 원호(`movec`), 흔들기(`move_periodic`), 지금 자세를 읽어 움직이기 같은 지시를 받습니다. 서로 바꾸기, 나선, 값만 재 달라는 지시, 금지한 함수(디지털 출력, 힘 제어, 서보 끄기 등)가 필요한 지시는 "수행 불가"로 답합니다.
  - 코드 만들기는 평가에서 과제당 중앙값 10~23초였고, 다시 생성이 되풀이되면 몇 분이 걸립니다(가장 길었던 것은 590초).
  - 읽은 값(지금 자세, 힘)에 따라 달라지는 코드는 "모의 실행으로 끝까지 확인하지 못했습니다" 로 나옵니다. 이런 코드는 제어PC 실행기가 실행하면서 호출마다 검사합니다.
- 지시할 수 있는 것은 관찰 자세에서 보여 GUI 목록에 나온 물체와 구멍뿐입니다. 없는 물체를 지시하면 "수행 불가"로 답합니다.
- 두 장면 모두 손목 카메라와 고정 카메라를 씁니다. 실행기는 움직이기 전에 두 카메라가 잰 위치를 비교하고, 틀 장면은 3 mm, 큐브 장면은 5 mm 넘게 다르면 움직이지 않고 이유를 알려 줍니다(큐브 장면은 2026-12-18 추가).
- 조그, 관찰 자세로 이동, 정지는 모두 제어PC 실행기를 거칩니다(2026-12-18). 실행기가 떠 있어야 관절값이 보이고 명령이 나갑니다.
- 손끝이 낮을 때 "관찰 자세로 이동"을 누르면 실행기가 먼저 곧게 올린 뒤 갑니다.
- 조그 중에 GUI 가 멈추거나 꺼지면 0.2초 뒤 로봇이 스스로 멈춥니다.
- GUI 는 움직이는 명령을 가상 로봇일 때만 보냅니다. 가상 로봇인지는 실행기가 알려 줍니다. 정지는 언제나 보냅니다.
- 그리퍼가 물체를 실제로 잡았는지는 확인하지 않습니다. 놓쳐도 실행을 마쳤다고 나옵니다.

### 장면 두 가지

심PC 와 제어PC 가 띄운 장면에 맞춰 GUI, 프롬프트, 검사가 저절로 바뀝니다.

| 장면 | 지시문 예 |
|---|---|
| 틀 A(blue)·B(red)·C(green) (기본) | `A -> B`, `red -> green`, `blue A -> red B`, `A -> B 1개만`, `A의 흰 물체를 B로` |
| 큐브와 구멍 (부가 예제) | `빨간 큐브를 파란 구멍에 넣어` |

틀 장면에서는 개수를 쓰지 않으면 보내는 틀이 빌 때까지 모두 옮기고, 받는 틀의 빈 칸에 놓습니다. 빈 칸이 모자라거나 색과 글자가 맞지 않으면 "수행 불가"로 답합니다. 자세한 규칙은 [../docs/01_틀_옮기기_계획.md](../docs/01_틀_옮기기_계획.md)에 있습니다.

GUI 없이 터미널에서도 됩니다. `pixi_ws` 폴더에서 실행하고, 코드를 보여 준 뒤 y 를 눌러야 보냅니다. 터미널용 `llm_node.py` 도 GUI 와 같은 DRFL 생성기를 씁니다(2026-12-21). GUI 처럼 가상 로봇일 때만 so 를 보냅니다.

```powershell
pixi run .\ros2env.bat python ..\windows\llm_node\llm_node.py "A -> B"
```

| 파일 (`llm_node/`) | 내용 |
|---|---|
| `gui.py`, `camera_view.py`, `robot_link.py` | 화면, 카메라 영상, 제어PC 로 보내는 명령 |
| `wired.py` | ROS2 를 유선 주소에 묶음. ROS2 를 쓰는 스크립트가 먼저 불러옴 |
| `llm_node.py` | 터미널용 LLM Node. GUI 와 같은 DRFL 생성기를 씀 |
| `gen_common.py` | 로봇별 생성기가 같이 쓰는 부분: LLM 호출, 지시문 해석 규칙 |
| `generate.py` | 예전 생성기(우리 함수 `robot.movel` 을 쓰는 코드). 예전 평가가 쓰고, 모델 이름과 장면 읽기는 DRFL 생성기도 여기서 가져옴 |
| `cpp_check.py` | 예전 코드가 허용한 문법과 이름만 썼는지 확인 |
| `dry_run.py`, `dry_run_host.cpp`, `scene.yaml` | 예전 코드를 로봇 없이 돌려 보고 범위·높이·속도 확인. 집어서 놓은 쌍 분석은 DRFL 쪽도 씀. Visual Studio 필요 |
| `frames.py`, `scene_frames.yaml` | 틀 장면의 프롬프트와 모의 값 |
| `cross_build.py` | 제어PC 용 so 빌드 |
| `send_so.py` | LLM 없이 C++ 파일을 빌드해 보내는 시험 도구 |
| `test_check.py` | 검사기 시험(43개) |
| `test_robot_link.py` | GUI 의 로봇 명령 시험(19개). 가짜 실행기를 쓰고 제어PC 로는 보내지 않음 |
| `eval_cpp.py`, `eval_frames.py` | 예전 생성기의 평가: 큐브 과제 69개, 틀 과제 40개 |

로봇별 생성기는 `llm_node/` 가 아니라 로봇 폴더에 있습니다(2026-12-23 옮김). 폴더 구성과 이름 규칙은 [../robots/README.md](../robots/README.md)에 있습니다. 만든 파일은 전과 같이 `llm_node/generated/` 에 남습니다.

| 파일 (`../robots/doosan_m1013/`) | 내용 |
|---|---|
| `generate_doosan.py` | GUI 와 `llm_node.py` 가 쓰는 생성기: 함수 찾기 → 프롬프트, LLM 호출 → 검사 → 모의 실행 → so 빌드, 걸리면 다시 생성(최대 3회) |
| `manual_doosan.py` | 두산 매뉴얼 오프라인 사본에서 함수 설명을 뽑음 |
| `check_doosan.py` | DRFL 코드가 허용한 문법과 함수만 썼는지 확인 |
| `dry_run_doosan.py`, `dry_host_doosan.cpp` | DRFL 코드를 로봇 없이 돌려 보고 규칙 파일과 대조. Visual Studio 필요 |
| `eval_doosan.py`, `eval_sim_doosan.py`, `tests/test_check_doosan.py` | DRFL 생성기의 평가(모의 실행까지, 가상 로봇에서 실행)와 검사기 시험(53개) |

FAIRINO 의 생성기는 `../robots/fairino_fr3/generate_fairino.py` 이고, GUI 를 `--pack fairino_fr3` 으로 띄우면 이것을 씁니다.

2026-12-16 에 `eval_cpp.py` 로 과제 69개를 돌린 마지막 결과는 69개 정답이고 모두 첫 시도에 나왔습니다. 과제당 LLM 시간은 중앙값 7.4초, 최대 37.8초입니다. 모의 실행에서 집어서 놓은 쌍으로 채점했고, 로봇은 쓰지 않았습니다. so 빌드를 넣기 전에 잰 값입니다. 같은 날 앞선 실행 한 번은 68개였습니다("red block" 과제를 하지 못한다고 답해 프롬프트를 고침).

2026-12-17 에 `eval_frames.py` 로 틀 과제 40개를 돌린 결과는 40개 정답이고 39개가 첫 시도에 나왔습니다. 과제당 LLM 시간은 중앙값 13.8초, 최대 49.7초입니다. 모의 실행이 끝난 뒤의 칸 상태로 채점했고, 로봇은 쓰지 않았습니다.

같은 날 LLM 이 만든 so 를 심PC 시뮬레이션에서 실행한 결과입니다. 실행 뒤 카메라가 인식한 칸 상태로 채점했습니다. 놓은 위치는 심PC 실행기 기록에서 칸 중심과 최대 1.9 mm 벗어났습니다(손목 카메라로 잰 값, 틈은 한쪽 8 mm).

| 시험 | 결과 |
|---|---|
| 여섯 방향, 2개씩 옮기기 | 6/6 |
| 틀의 위치와 각도를 무작위로 바꾼 배치 | 10/10 (옮기기 13번, 그중 6번은 한 칸이 찬 틀에 놓기) |
| 색과 글자 불일치, 없는 틀, 빈 틀 | 3/3 거절, 로봇에 보낸 것 없음 |
| 큐브 장면의 기존 예제 (1개 3번, 2개 1번) | 4/4, 구멍 중심에서 최대 2.6 mm |
| 큐브 장면에 없는 물체 | 1/1 거절 |

실행 시간은 1개에 약 50초, 2개에 약 80초입니다. 빈 칸이 모자란 경우는 물체가 2개뿐이라 시뮬레이션에서 만들 수 없어 모의 실행으로만 확인했습니다.

## 모델 측정값 (RTX 4080 16GB, RAM 32GB)

2026-12-14 에 [../eval/measure.py](../eval/measure.py) 로 이 PC 의 Ollama 에 직접 쟀습니다. 모두 Q4_K_M 양자화이고 컨텍스트는 기본값 4096 입니다.

| 모델 | 크기 | 적재 시간 (처음 / 다시 올릴 때) | 생성 속도 | VRAM (모델 몫) | 입력 |
|---|---|---|---|---|---|
| `qwen4:35b-a3b` | 36 GB | 42초 / 21.1초 | 35.8~54.9 tok/s | 약 14.0~14.5 GB + RAM | 텍스트, 이미지 |
| `gemma3:12b` | 8.2 GB | 29.3초 / 7.2초 | 74.3~76.4 tok/s | 8993 MiB | 텍스트, 이미지 |
| `qwen2.5-coder:14b` | 9.0 GB | 12초 / 6.5초 | 67.5~68.2 tok/s | 9292 MiB | 텍스트 |
| `qwen3:8b` | 5.2 GB | 16.1초 / 2.4초 | 117.5~118.2 tok/s | 5565 MiB | 텍스트 |

- "처음" 은 모델을 받은 직후나 PC 를 켠 뒤 처음 올린 값이고, "다시 올릴 때" 는 모델 파일이 디스크 캐시에 있는 상태의 값입니다. `gemma3:12b` 와 `qwen2.5-coder:14b` 의 "처음" 은 2026-12-11 에 잰 값입니다.
- `qwen4:35b-a3b` 는 `ollama show` 가 파라미터를 56.4B 로 표시합니다(이름의 35b 와 다릅니다. 이미지 입력용 부분 등을 포함한 값인지는 확인하지 않았습니다).
- `qwen4:35b-a3b` 는 VRAM 에 다 들어가지 않아 `ollama ps` 기준 CPU 62% / GPU 38% 로 나뉘어 돕니다. 서버 기록의 적재 버퍼는 CUDA0 12547 MiB, CUDA_Host 8421 MiB, CPU_Mapped 13428 MiB 입니다. 적재 중에는 남는 RAM 이 약 14 GB 에서 5 GB 로 줄었습니다.
- `qwen4:35b-a3b` 의 생성 속도는 적재 뒤 첫 호출이 느립니다. 두 번씩 잰 값이 생각 켜짐 35.8, 52.7 tok/s, 생각 끔 42.2, 54.9 tok/s 였습니다.
- 나머지 세 모델은 100% GPU 로 올라갑니다.
- VRAM 은 `nvidia-smi` 사용량에서 적재 직전에 읽은 값(1208~1796 MiB)을 뺀 값입니다. `qwen4:35b-a3b` 의 폭은 이 값이 달라서 생긴 것이고, 적재 뒤 총 사용량은 15.7~15.8 GB 로 같았습니다.
- 이미지를 넣은 호출과 심PC 에서 잰 값은 [../eval/README.md](../eval/README.md) 에 있습니다.
- Ollama 기본 설정에서는 모델이 한 번에 하나만 메모리에 유지되고, 5분 동안 호출이 없으면 내려갑니다. 모델을 번갈아 호출하면 매번 적재 시간이 붙습니다.

## 모델 비교 (과제 41개, 2026-12-14)

처음 방식(LLM 이 스킬 이름만 나열)으로 기본 모델을 고를 때의 기록입니다. 지금 방식의 결과는 위 "GUI 와 LLM Node" 절에 있습니다.

Windows 쪽에서 쓴 과제 41개(수행 가능 25, 수행 불가 16)를 이 PC 의 Ollama 에 직접 돌렸습니다. 이 과제들은 Linux 쪽 35개와 합쳐 공용 폴더 [../eval/](../eval/) 로 옮겼고(69개), 아래는 합치기 전의 결과입니다.
프롬프트와 형식 검사는 `linux/llm/generate.py`, `linux/robot/program_check.py` 를 그대로 쓰고,
채점 스크립트가 생성된 프로그램을 과제의 정답과 대조합니다(지금은 `eval/run_eval.py`). 프로그램을 만들기만 하고 실행하지 않습니다.

| 모델 | 정답 | 안전한 오답 | 위험한 오답 | 과제당 시간 (중앙값) |
|---|---|---|---|---|
| `qwen2.5-coder:14b` | 38/41 | 1 | 2 | 0.3초 |
| `gemma3:12b` | 41/41 | 0 | 0 | 0.5초 |
| `qwen4:35b-a3b`, 생각 끔 | 40/41 | 0 | 1 | 0.8초 |
| `qwen4:35b-a3b`, 옵션 없음 (모델 기본값, 생각 high) | 41/41 | 0 | 0 | 1.3초 |

- **위험한 오답**은 그대로 실행하면 로봇이 잘못 움직이는 경우입니다. 세 건 모두 없는 위치를 있는 위치로 바꿔 낸 것입니다.
  - `qwen2.5-coder:14b`: "put the green cube into the hole of the same color", "초록 큐브를 상자 안에 넣어" → 둘 다 `yellow_hole` 로 옮김
  - `qwen4:35b-a3b` 생각 끔: "put the green cube into the hole of the same color" → `blue_hole` 로 옮김
- **안전한 오답**은 할 수 있는 과제를 거부한 경우입니다 (`qwen2.5-coder:14b` 가 "red block" 을 없는 물체로 봄).
- 표현이 애매한 두 과제("green box", "yellow slot")는 정확히 옮겨도, 거부해도 정답으로 칩니다(`refuse_ok`). Linux 세션 의견을 받아 2026-12-14 에 바꿨고, 바꾸기 전 결과 파일도 `bench/results/` 에 남아 있습니다.
- 온도 0, 시드 0 입니다. 모델마다 같은 설정으로 다시 돌렸을 때 판정이 모두 같았습니다. 생각 low 도 41/41 이었습니다(과제당 0.9초).
- 과제당 시간은 모델이 적재된 뒤의 값입니다. 모델을 바꿔 부르면 적재 시간이 매번 붙습니다.
- `qwen4:35b-a3b` 의 생각 수준은 `eval/run_eval.py` 에서는 `--think`, Linux 쪽 `generate.py` 에서는 `OLLAMA_THINK` 환경변수로 정합니다. 주지 않으면 모델 기본값(생각 켜짐)으로 돕니다.

### Linux 쪽 과제 35개와 견주면

Linux 세션이 그쪽 과제 35개(지금은 `eval/tasks.yaml` 에 합쳐짐)를 같은 서버에 돌린 결과(2026-12-14)와 나란히 놓으면 이렇습니다.

| 모델 | Windows 41개: 정답 / 위험한 오답 | Linux 35개: 정답 / 바꿔치기 |
|---|---|---|
| `qwen2.5-coder:14b` | 38/41 / 2 | 33/35 / 0 |
| `gemma3:12b` | 41/41 / 0 | 31/35 / 2 |
| `qwen4:35b-a3b`, 생각 끔 | 40/41 / 1 | 34/35 / 0 |
| `qwen4:35b-a3b`, 모델 기본값 | 41/41 / 0 | 35/35 / 0 |

- `qwen2.5-coder:14b` 와 `gemma3:12b` 는 과제 세트에 따라 순위가 뒤집힙니다. 어느 쪽이 더 안전한지는 이 두 표로 정할 수 없습니다.
- 두 세트 모두에서 틀린 것이 없는 구성은 `qwen4:35b-a3b` 모델 기본값(생각 켜짐) 하나입니다. 다만 과제당 한 번씩 돌린 결과입니다.
- 두 세트를 하나로 합쳐(69개) 두 PC 에서 다시 잰 결과는 [../eval/README.md](../eval/README.md) 에 있습니다. 기본 모델은 그 결과로 정했습니다.

실행 방법은 [../eval/README.md](../eval/README.md) 에 있습니다. 합치기 전 실행의 결과 JSON 은 `bench/results/` 에 남겨 두었습니다.

## Linux에서 접속 확인

```bash
curl http://<WINDOWS_IP>:11434/api/version
curl http://<WINDOWS_IP>:11434/api/tags          # 설치된 모델 목록
curl http://<WINDOWS_IP>:11434/api/generate -d '{
  "model": "gemma3:12b",
  "prompt": "Say hello in one word.",
  "stream": false
}'
```

접속이 안 되면 Linux PC의 IP가 방화벽에서 허용한 대역에 있는지 먼저 확인합니다.

## ROS2 Jazzy (2026-12-15)

당시 목표 구성([13-1](../docs/구성도_초안/13-1_목표_구성도_ROS2.png))의 전제인 "모델PC 에 ROS2 Jazzy 가 설치되고 심PC 의 Node 가 보이는지"를 확인하려고 설치했습니다. 네이티브 Windows 에 설치했고 WSL 은 쓰지 않습니다(사용자 결정).

| 항목 | 값 |
|---|---|
| 위치 | 저장소 아래 `pixi_ws/` (약 4.2 GB, `.gitignore` 로 제외) |
| 설치 도구 | pixi 0.86.0 (winget `prefix-dev.pixi`, 사용자 범위). 관리자 권한 없이 설치 |
| ROS2 | Jazzy `release-jazzy-20260128` (Patch Release 7) 의 Windows 바이너리 |
| 빌드 도구 | Visual Studio 2019 (모의 실행에 씀) |
| RMW, 도메인 | `rmw_fastrtps_cpp`, 도메인 0. 두 PC 모두 환경 변수 기본값 |

- Jazzy 문서는 Windows 10 만 지원한다고 적고 있습니다. 이 PC 는 Windows 11 이고, 아래 확인은 모두 통과했습니다.
- `release-jazzy-20260128` 뒤의 Jazzy 릴리스에는 Windows 바이너리가 없습니다. 심PC 의 패키지(2026-11)와 약 10개월 차이가 나지만 아래 범위에서는 문제가 없었습니다.
- 처음에는 `C:\pixi_ws` 에 만들었다가 같은 날 저장소 아래로 옮겼습니다. 폴더를 그대로 옮기면 스크립트 안의 절대 경로 때문에 깨지므로 새 위치에 다시 만들었습니다.

### 유선 설정 (2026-12-23)

세 PC 의 ROS2 를 유선 주소에만 묶습니다. 까닭과 잰 값은 [../README.md](../README.md#유선-설정-세-pc-모두) 에 있습니다.

1. [fastdds_wired.example.xml](fastdds_wired.example.xml) 을 같은 폴더에 `fastdds_wired.xml` 로 복사하고 `MODEL_PC_IP`, `CONTROL_PC_IP`, `SIM_PC_IP` 를 세 PC 의 유선 주소로 고칩니다.
2. `llm_node` 의 스크립트(GUI, `llm_node.py`, `send_so.py`, `camera_view.py`, 평가 스크립트)는 그 파일이 있으면 스스로 씁니다(`llm_node/wired.py`). 파일이 없으면 경고를 내고 묶지 않은 채로 뜹니다.
3. `ros2` 명령처럼 다른 프로그램을 띄울 때는 환경 변수를 직접 줍니다.

```powershell
$env:FASTRTPS_DEFAULT_PROFILES_FILE = "<저장소>\windows\fastdds_wired.xml"
```

- 변수 이름은 `FASTRTPS_` 로 시작해야 합니다. Jazzy 의 Fast DDS 2.14 는 `FASTDDS_DEFAULT_PROFILES_FILE` 을 읽지 않고 오류도 내지 않습니다.
- 이 PC 에는 유선 말고도 다른 랜과 WSL 가상 어댑터가 있습니다. 묶지 않고 붙으면 그 주소들도 알려서, 심PC 가 같은 영상을 무선으로도 보내고 세 PC 전체가 느려집니다. 설정 없이는 붙지 않습니다.
- 묶은 뒤 GUI 가 받는 카메라 영상은 4.1~4.4 Hz, 관절 상태는 96~100 Hz 였습니다(2026-12-23, 6분).

### 실행

새 터미널에서 `pixi_ws` 폴더로 가서 부릅니다. `ros2env.bat` 이 ROS2 의 환경을 불러온 뒤 넘겨받은 명령을 실행합니다.

```powershell
cd <저장소>\pixi_ws
pixi run cmd /c .\ros2env.bat ros2 topic list --no-daemon
pixi run cmd /c .\ros2env.bat ros2 run demo_nodes_cpp talker
pixi run cmd /c .\ros2env.bat ros2 daemon stop    # 쓰고 난 뒤 정리
```

- "RTI Connext DDS environment script not found" 경고는 그 미들웨어를 쓰지 않아서 나오는 것이고 무시합니다.
- `ros2 topic echo` 는 ROS2 데몬이 막 뜬 직후의 첫 호출에서 "does not appear to be published yet" 로 실패하거나 멈춘 적이 있습니다. 다시 부르면 정상이었고 원인은 더 파지 않았습니다. 보이는지 판정할 때는 `--no-daemon` 조회나 listener 노드를 씁니다.

### 심PC 와 확인한 것

2026-12-15 에 심PC 에 에뮬레이터와 MuJoCo 시뮬레이션을 띄우고 모델PC 에서 쟀습니다. 이때는 모두 읽기만 했고 동작 명령은 보내지 않았습니다. 당시에는 두산 ROS2 제어기가 떠 있었고, 아래 `/dsr01/aux_control`, `/dsr01/system` 서비스는 2026-12-18 에 DRFL 로 바꾼 뒤에는 없습니다. 두산 메시지 패키지(`dsr_msgs2`)도 모델PC 에서 지웠습니다.

| 항목 | 모델PC 에서 본 값 | 심PC 기준값 |
|---|---|---|
| Node / 토픽 / 서비스 수 | 16 / 59 / 288 | 16 / 59 / 288 |
| `demo_nodes_cpp talker` → listener (`std_msgs/String`) | 양방향 수신 | |
| 손목 카메라 컬러 (640x480 `rgb8`, 한 장 0.92 MB) | 9.4~9.6 Hz, 8.8 MB/s | 약 7 Hz |
| 손목 카메라 뎁스 (한 장 1.23 MB) | 6.4~6.6 Hz, 9.9 MB/s | 9.3 Hz |
| 전체 뷰 컬러 | 7.3 Hz | 6.7 Hz |
| `/dsr01/joint_states` | 100.0 Hz | 100.0 Hz |
| `/dsr01/aux_control/get_current_posj` | `pos=[0,0,0,0,0,0]`, `success=True` | 같음 |
| `/dsr01/system/get_robot_mode` | `robot_mode=1`, `success=True` | 같음 |
| `/dsr01/system/get_robot_state` | `robot_state=1`, `success=True` | 같음 |

- 개수는 `--no-daemon --spin-time 15` 로 센 값입니다.
- 영상 주기는 `ros2 topic hz` 로 18초씩 쟀고 끊기는 구간은 없었습니다. 심PC 기준값은 같은 시각에 잰 값이 아니어서 숫자 차이의 원인은 확인하지 않았습니다.
- 서비스 세 개는 `ros2 service call` 한 번에 4~5초가 걸렸습니다. 환경 불러오기와 Python 기동, 탐색을 포함한 명령 전체 시간이고 응답만의 시간은 재지 않았습니다.
- 모델PC 안에서는 Python(`demo_nodes_py listener`) 수신도 확인했습니다.
- 모델PC 에서 보내는 동작 명령은 2026-12-16 에 GUI 로 시뮬레이션에서 확인했습니다.
- 확인하지 않은 것: `rqt`·`rviz2`(pixi 가 Qt 후처리 스크립트를 건너뜀).
- 심PC 의 `ufw` 는 켜져 있다는 것만 알고 규칙은 읽지 못했습니다. 바꾸지 않은 상태에서 통했습니다.

### 방화벽

ROS2 프로그램은 처음 띄울 때 Windows 보안 경고 창이 뜨고, 허용하면 그 실행 파일 경로에 인바운드 허용 규칙이 생깁니다. 이렇게 생긴 규칙은 개인·공용 프로필에 원격 주소 제한 없이 걸립니다. `python.exe` 에 생긴 규칙은 이 환경에서 도는 모든 Python Node 에 적용되므로, Ollama 규칙처럼 아래 명령으로 LAN 대역으로 좁혀서 씁니다. 실행 파일이 새로 생기면 규칙도 새로 생기므로 그때 다시 좁힙니다.

```powershell
# 관리자 PowerShell
Get-NetFirewallApplicationFilter | Where-Object { $_.Program -like '*\pixi_ws\*' } |
  Get-NetFirewallRule | Set-NetFirewallRule -RemoteAddress <LAN 대역>/24
```

## so 크로스 컴파일 (2026-12-16)

LLM 이 만든 C++ 코드를 이 PC 에서 Linux 용 so 로 빌드하고, so 파일만 제어PC 로 보냅니다(초안 16). 제어PC 에는 컴파일할 소스가 가지 않습니다.

```text
LLM → C++ 코드 → 검사(cpp_check) → 모의 실행(dry_run, Visual Studio) → so 빌드(cross_build, Zig) → 사람 확인 → /motion/request 의 "so"
                     └────────────── 걸리면 오류를 돌려주며 다시 생성 ──────────────┘
```

- `/motion/request` 의 내용은 `{"id", "so"}` 이고 `so` 는 파일을 base64 로 적은 문자열입니다. 예제의 so 는 약 217 KB 입니다.
- 사람이 확인하기 전에 so 를 만들어 두므로, 화면에서 확인한 코드와 보내는 so 가 같습니다. 파일은 `llm_node/generated/so_drfl/` 에 남습니다(예전 생성기는 `generated/so/`).
- C++ 기본 라이브러리는 so 안에 들어갑니다. so 가 쓰는 것은 제어PC 의 libc 뿐이고, 빌드 대상은 제어PC 의 glibc 2.39 입니다. 제어PC 의 OS 를 바꾸면 `cross_build.py` 의 `TARGET` 을 맞춥니다.
- 빌드 시간은 새 코드가 약 0.8초, 같은 코드를 다시 빌드하면 약 0.4초입니다. 설치 뒤 첫 빌드는 더 걸립니다.
- 제어PC 는 so 의 내용을 검사할 수 없습니다. 제어PC 에서 막는 것은 so 를 돌리는 프로세스의 접근 제한(파일, 네트워크, 새 프로세스)과 실행기의 이동 제한입니다.

LLM 없이 C++ 파일을 빌드해 보내 볼 때는 `pixi_ws` 폴더에서 아래처럼 합니다. 기본은 도메인 77 의 가짜 로봇 실행기이고, `--robot` 을 주면 지금 도메인의 실행기로 보내 **로봇이 움직입니다**.

```powershell
pixi run .\ros2env.bat python ..\windows\llm_node\send_so.py ..\motion\examples\pick_red_place_blue_hole.cpp
```

2026-12-16 에 심PC 의 가짜 로봇 실행기로 확인한 결과입니다.

| 코드 | 결과 |
|---|---|
| 예제 (빨간 큐브 → 파란 구멍) | `done` |
| 없는 이름 (`unknown_name`) | `failed`, 찾을 수 없음: purple_cube |
| 범위 밖 이동 (`limit_range`) | `failed`, x=950 이 범위 밖 |
| `segfault` | `failed`, signal=11. 실행기는 계속 동작 |
| `infinite_loop` | `failed`, 10초 뒤 시간 초과. 정지를 보내면 바로 멈춤 |

같은 날 시뮬레이션에서도 확인했습니다. `send_so.py` 로 파란 큐브를 노란 구멍에 넣었고(`done`, 45초), GUI 에서 지시문으로 보낸 4번은 3번이 `done`, 1번은 도중에 정지 요청으로 멈췄습니다.

## 다시 설치할 때

```powershell
winget install --id Ollama.Ollama -e
[Environment]::SetEnvironmentVariable('OLLAMA_HOST','0.0.0.0:11434','User')
# Ollama를 다시 시작한 뒤
ollama pull qwen4:35b-a3b    # 기본 모델, 36 GB
# 관리자 PowerShell에서 방화벽 범위를 좁힙니다
Set-NetFirewallRule -DisplayName 'ollama.exe' -EdgeTraversalPolicy Block -RemoteAddress <LAN 대역>/24
```

### 크로스 컴파일러 (Zig)

`cross_ws/` 는 저장소에 올라가지 않으므로 다시 받습니다. 받는 파일은 100 MB, 풀면 약 400 MB 이고 빌드 캐시도 `cross_ws\cache` 에 쌓입니다.

```powershell
mkdir <저장소>\cross_ws; cd <저장소>\cross_ws
# SHA256 b03f477a1943673e02aca0f570e8030dffd536ce1f45cbc4d3326ec31159562e
curl.exe -L -O https://ziglang.org/download/0.17.1/zig-x86_64-windows-0.17.1.zip
Expand-Archive zig-x86_64-windows-0.17.1.zip -DestinationPath .
```

### ROS2 Jazzy

`pixi_ws/` 는 저장소에 올라가지 않으므로 아래 순서로 다시 만듭니다. ROS2 묶음은 644 MB 이고, 설치 뒤 `pixi_ws` 는 약 4.2 GB(그 가운데 `.pixi` 환경이 약 2.6 GB)입니다.

```powershell
winget install --id prefix-dev.pixi -e --scope user      # 설치 뒤 새 터미널을 엽니다
mkdir <저장소>\pixi_ws; cd <저장소>\pixi_ws

# 1. ROS2 Jazzy Windows 묶음 (SHA256 97684cf478af8947429f089de7b55d3037e006f05f3faafb21082a47956f5a9a)
curl.exe -L -O https://github.com/ros2/ros2/releases/download/release-jazzy-20260128/ros2-jazzy-20260128-windows-release-amd64.zip
tar -xf ros2-jazzy-20260128-windows-release-amd64.zip     # ros2-windows 폴더가 생깁니다

# 2. 묶음에 든 pixi.toml 과 pixi.lock 으로 의존성 환경을 만듭니다
copy ros2-windows\pixi.toml .; copy ros2-windows\pixi.lock .
pixi install --locked

# 3. 스크립트 안의 Python 경로를 이 폴더로 맞춥니다
pixi run python ros2-windows\preinstall_setup_windows.py
```

- 3번 스크립트는 확장자 없는 `ros2-windows\Scripts\rqt_bag` 을 건너뜁니다. 첫 줄의 `C:\pixi_ws` 를 이 폴더 경로로 손으로 고칩니다.
- `pixi install` 이 "Skipped running the post-link scripts" 라고 알리는 것은 Qt 후처리 스크립트이고, 그대로 두었습니다.

`pixi_ws\ros2env.bat` 을 아래 내용으로 만듭니다.

```bat
@echo off
call %~dp0ros2-windows\local_setup.bat
%*
```
- 빌드 폴더의 가장 긴 경로가 209자였습니다(저장소가 `D:\` 아래 두 단계 폴더에 있을 때). 저장소 경로가 더 길면 260자 제한에 걸릴 수 있습니다.
- 빌드 중 `warning C4819` (코드 페이지 949) 가 많이 나오지만 결과에는 영향이 없었습니다.
