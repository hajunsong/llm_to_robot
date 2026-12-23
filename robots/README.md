# robots: 로봇마다 다른 것

로봇에 매인 코드와 값은 로봇마다 폴더 하나에 둡니다. 지금은 두 개입니다.

| 폴더 | 로봇 | 제조사 라이브러리 | 가상 제어기 |
|---|---|---|---|
| [doosan_m1013/](doosan_m1013/) | 두산 M1013 | DRFL (`CDRFLEx`) | 두산 에뮬레이터 (Docker) |
| [fairino_fr3/](fairino_fr3/) | FAIRINO FR3 V6.0 | fairino-cpp-sdk (`FRRobot`) | SimMachine (Docker) |

제조사가 배포한 것(SDK, 헤더, 매뉴얼 사본, URDF, 메시)은 저장소에 올리지 않습니다.

## 이름 규칙

- **코드 파일**(C++, Python)은 `<역할>_<로봇>` 으로 적습니다: `generate_doosan.py`, `generate_fairino.py`, `pass_doosan.cpp`, `pass_fairino.cpp`. 두 로봇의 파일이 한 프로그램에 같이 빌드되거나 불려 와도 이름이 겹치지 않습니다.
- **값 파일**(`rules.yaml`, `robot.yaml`, `prompt.md`, `sim/pids.yaml`)은 폴더로 구분되므로 역할만 적습니다.
- **생성된 코드가 포함하는 헤더**는 이름을 바꾸지 않습니다: 두산 `include/motion_drfl.h`, FAIRINO `include/motion_robot.h`. 이 이름은 프롬프트와 생성 코드에 들어가므로 바꾸면 생성 결과가 달라집니다.
- **실행기의 옵션**도 그대로입니다: 두산 `--robot drfl`, FAIRINO `--robot fairino_fr3`.

## 폴더 안의 구성

| 자리 | 내용 | 두산 | FAIRINO |
|---|---|---|---|
| 맨 위 | 생성기: 지시문 → 코드 → 검사 → 모의 실행 → so 빌드. 모델PC 에서 돈다 | `generate_doosan.py`, `check_doosan.py`, `dry_run_doosan.py`, `dry_host_doosan.cpp`, `manual_doosan.py`, `header_doosan.py` | `generate_fairino.py`, `check_fairino.py`, `dry_run_fairino.py`, `dry_host_fairino.*`, `manual_fairino.py`, `pose_fairino.py`, `pack_fairino.py` |
| 맨 위 | 함수 허용·금지와 인자 규칙. 생성기와 실행기가 같이 읽는다 | `rules.yaml`, `check_rules_doosan.py` | `rules.yaml`, `check_rules_fairino.py`, `unsupported.yaml` |
| 맨 위 | 로봇의 값과 프롬프트의 로봇 문단 | (생성기와 `linux/motion_runner/config/runner.yaml` 에 있음) | `robot.yaml`, `prompt.md` |
| `include/` | 생성된 코드가 포함하는 헤더 | `motion_drfl.h` | `motion_robot.h` |
| `runner/` | 실행기에 빌드해 넣는 것: 연결, 호출의 규칙 대조, 자식 쪽 전달 함수, 전달 코드를 만드는 스크립트. 제어PC 에서 빌드한다 | `backend_doosan.*`, `pass_doosan.*`, `child_doosan.inc`, `gen_doosan.py` | `backend_fairino.*`, `pass_fairino.*`, `wire_fairino.h`, `child_fairino.inc`, `gen_fairino.py`, `set_tool_fairino.cpp` |
| `sim/` | 시뮬레이션을 띄우는 것. 심PC 에서 돈다 | `sim_doosan.launch.py`, `pids.yaml` | `sim_fairino.launch.py`, `pids.yaml`, `model.yaml`, `inertia.yaml`, `run_sim.sh`, `README.md` |
| `tests/` | 검사기와 모의 실행의 시험, 시험에 쓴 코드 | `test_check_doosan.py` | `test_check_fairino.py`, `check_cases_fairino.py`, `*.cpp` |
| 맨 위 | 평가 도구 | `eval_doosan.py`, `eval_sim_doosan.py`, `trace_sim_doosan.py` | (없음) |

생성기는 로봇마다 따로 둡니다(사용자 결정 2026-12-23). 두 생성기가 같이 쓰는 것은 로봇과 무관한 도구뿐이고 [../windows/llm_node/](../windows/llm_node/) 에 있습니다: LLM 호출과 지시문 규칙(`gen_common.py`), 틀 장면(`frames.py`), so 빌드(`cross_build.py`), 문법 검사의 공통 부분(`cpp_check.py`), 집어서 놓은 쌍 분석(`dry_run.py`).

## 쓰는 법

모델PC, `pixi_ws` 폴더에서:

```powershell
pixi run .\ros2env.bat python ..\robots\doosan_m1013\generate_doosan.py "A -> B"         # 코드만 만든다. 로봇은 움직이지 않는다
pixi run .\ros2env.bat python ..\robots\fairino_fr3\generate_fairino.py "A -> B"
pixi run .\ros2env.bat python ..\robots\doosan_m1013\tests\test_check_doosan.py          # 검사기 시험 (53개)
pixi run .\ros2env.bat python ..\robots\fairino_fr3\tests\test_check_fairino.py          # 검사기 시험 (59개)
pixi run .\ros2env.bat python ..\robots\doosan_m1013\check_rules_doosan.py               # 규칙 파일이 헤더와 맞는지
pixi run .\ros2env.bat python ..\robots\fairino_fr3\check_rules_fairino.py
```

GUI 와 `llm_node.py` 는 두산의 생성기를 쓰고, GUI 에 `--pack fairino_fr3` 을 주면 FAIRINO 의 생성기를 씁니다. 실행기와 시뮬레이션을 띄우는 명령은 [../linux/README.md](../linux/README.md) 와 [fairino_fr3/sim/README.md](fairino_fr3/sim/README.md) 에 있습니다.

로봇을 바꿀 때는 세 PC 에서 띄운 것(시뮬레이션, 실행기, GUI)을 모두 끄고 같은 로봇으로 다시 띄웁니다.

## 폴더 밖에 남은 로봇의 것

- **실행기의 기본값이 두산입니다.** `linux/motion_runner/config/runner.yaml` 의 팔 치수·범위·관찰 자세, `src/` 의 기본 토픽 이름(`dsr01`)과 관절 이름. FAIRINO 는 `robot.yaml` 의 값으로 덮어씁니다.
- **실행기는 로봇의 코드를 빌드해 넣습니다.** 새 로봇을 붙이면 `linux/motion_runner/CMakeLists.txt`, `src/main.cpp`, `src/child.cpp` 에 그 로봇의 갈래를 더하고 제어PC 에서 다시 빌드합니다.
- **모의 장면.** `windows/llm_node/scene.yaml`, `scene_frames.yaml` 은 두산 장면의 좌표입니다. 실행기가 떠 있지 않을 때 두산 생성기가 씁니다.
- **시뮬레이션 모델.** `linux/sim/model_builder.py` 에 두산 모델을 만드는 부분과 두 로봇이 같이 쓰는 부분(장면, 그리퍼, 카메라)이 함께 있습니다. FAIRINO 의 모델은 `linux/sim/robot_model.py` 가 만듭니다.
- **GUI.** 조그의 축 번호와 손끝 높이 계산이 두산의 것입니다. FAIRINO 에서는 조그와 손끝 높이 표시가 꺼집니다.
