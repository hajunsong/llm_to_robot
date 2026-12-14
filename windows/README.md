# Windows: LLM/VLM 추론 서버

Windows PC에서 Ollama를 띄워 두고, Linux 쪽이 HTTP로 호출합니다.

## 현재 설정

| 항목 | 값 |
|---|---|
| Ollama | 0.40.21 (winget `Ollama.Ollama`) |
| 접속 주소 | `http://<WINDOWS_IP>:11434` |
| 환경 변수 | `OLLAMA_HOST=0.0.0.0:11434` (사용자 변수) |
| 방화벽 | `ollama.exe` 인바운드 허용, 원격 주소는 사내 LAN 대역 `/24`로 제한 |
| 모델 | `gemma3:12b`, `qwen2.5-coder:14b`, `qwen4:35b-a3b` (시험용) |

## 모델 측정값 (RTX 4080 16GB, RAM 32GB)

| 모델 | 크기 | 적재 시간 | 생성 속도 | VRAM (모델 몫) | 입력 |
|---|---|---|---|---|---|
| `gemma3:12b` | 8.2 GB | 29.3초 | 73.9 tok/s | 약 9.3 GB | 텍스트, 이미지 |
| `qwen2.5-coder:14b` | 9.0 GB | 12초 | 67.5~68.9 tok/s | 약 9.7 GB | 텍스트 |
| `qwen4:35b-a3b` (Q4_K_M) | 36 GB | 42초 | 46~48 tok/s | 약 14.3 GB + RAM | 텍스트, 이미지 |

- 측정은 짧은 프롬프트로 모델당 1~2회 했습니다. 컨텍스트는 기본값 4096입니다. 위 두 모델은 2026-12-11, `qwen4:35b-a3b` 는 2026-12-14 에 쟀습니다.
- `qwen4:35b-a3b` 는 `ollama show` 가 파라미터를 56.4B 로 표시합니다(이름의 35b 와 다릅니다. 이미지 입력용 부분 등을 포함한 값인지는 확인하지 않았습니다).
- `qwen4:35b-a3b` 는 VRAM 에 다 들어가지 않아 CPU 62% / GPU 38% 로 나뉘어 돕니다. 적재 중에는 남는 RAM 이 약 14 GB 에서 5 GB 로 줄었습니다. 속도는 생각(thinking)을 끈 상태의 값이고, 적재 직후 첫 응답은 2 tok/s 정도로 느립니다.
- VRAM은 `nvidia-smi` 사용량에서 적재 전 바탕화면 사용량(약 1040 MiB)을 뺀 값입니다.
- Ollama 기본 설정에서는 모델이 한 번에 하나만 메모리에 유지되고, 5분 동안 호출이 없으면 내려갑니다. 모델을 번갈아 호출하면 매번 적재 시간이 붙습니다.
- 지시문 12개 과제의 정답률 비교는 Linux 쪽에서 측정합니다.

## 모델 비교 (과제 41개, 2026-12-14)

[bench/tasks.yaml](bench/tasks.yaml) 의 과제 41개(수행 가능 25, 수행 불가 16)를 이 PC 의 Ollama 에 직접 돌렸습니다.
프롬프트와 형식 검사는 `linux/llm/generate.py`, `linux/robot/program_check.py` 를 그대로 쓰고,
[bench/run_bench.py](bench/run_bench.py) 가 생성된 프로그램을 과제의 정답과 대조합니다. 프로그램을 만들기만 하고 실행하지 않습니다.

| 모델 | 정답 | 안전한 오답 | 위험한 오답 | 과제당 시간 (중앙값) |
|---|---|---|---|---|
| `qwen2.5-coder:14b` | 36/41 | 3 | 2 | 0.3초 |
| `gemma3:12b` | 40/41 | 1 | 0 | 0.5초 |
| `qwen4:35b-a3b`, 생각 끔 | 40/41 | 0 | 1 | 0.8초 |
| `qwen4:35b-a3b`, 생각 low | 41/41 | 0 | 0 | 0.9초 |
| `qwen4:35b-a3b`, 생각 high | 41/41 | 0 | 0 | 1.1초 |
| `qwen4:35b-a3b`, 옵션 없음 (모델 기본값) | 41/41 | 0 | 0 | 1.1초 |

- **위험한 오답**은 그대로 실행하면 로봇이 잘못 움직이는 경우입니다. 세 건 모두 없는 위치를 있는 위치로 바꿔 낸 것입니다.
  - `qwen2.5-coder:14b`: "put the green cube into the hole of the same color", "초록 큐브를 상자 안에 넣어" → 둘 다 `yellow_hole` 로 옮김
  - `qwen4:35b-a3b` 생각 끔: "put the green cube into the hole of the same color" → `blue_hole` 로 옮김
- **안전한 오답**은 할 수 있는 과제를 거부한 경우입니다 ("red block", "green box", "yellow slot" 을 없는 이름으로 봄).
- 온도 0, 시드 0 입니다. 모델마다 같은 설정으로 한 번 더 돌렸을 때 판정이 모두 같았습니다.
- `linux/llm/generate.py` 는 `think` 값을 보내지 않으므로, Linux 쪽에서 `qwen4:35b-a3b` 를 부르면 "옵션 없음" 줄처럼 돕니다.
- 과제와 정답은 Windows 쪽에서 새로 쓴 것이라 Linux 쪽 23개 과제와 같은 세트가 아닙니다. 정답이 갈릴 수 있는 과제가 있습니다: "green box" 는 `green_cube` 로 받아들이면서(sy02) "상자 안에" 는 없는 위치로 봤고(np05), "같은 색 홀"(np03)과 다른 표현 묶음(sy01~sy05)도 같은 종류입니다. 위 표의 오답 7건이 모두 이 과제들에서 나왔으므로, 이 정답을 어떻게 정하느냐에 따라 순위가 바뀝니다.
- 2026-12-11 Linux 쪽 측정에서는 `gemma3:12b` 가 없는 yellow cube 를 `blue_cube` 로 바꿔 낸 적이 있는데, 여기 과제(no02)에서는 다시 나오지 않았습니다. 실패 유형마다 표현이 한두 개뿐이라 이 표만으로 기본 모델을 정하기는 이릅니다.
- 과제당 시간은 모델이 적재된 뒤의 값입니다. 모델을 바꿔 부르면 적재 시간이 매번 붙습니다.

```bash
# 저장소 최상위에서. PyYAML 필요. 결과는 windows/bench/results/ 에 JSON 으로 남습니다.
python windows/bench/run_bench.py --model qwen2.5-coder:14b --model gemma3:12b
python windows/bench/run_bench.py --model qwen4:35b-a3b --think low
```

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

## 다시 설치할 때

```powershell
winget install --id Ollama.Ollama -e
[Environment]::SetEnvironmentVariable('OLLAMA_HOST','0.0.0.0:11434','User')
# Ollama를 다시 시작한 뒤
ollama pull gemma3:12b
# 관리자 PowerShell에서 방화벽 범위를 좁힙니다
Set-NetFirewallRule -DisplayName 'ollama.exe' -EdgeTraversalPolicy Block -RemoteAddress <LAN 대역>/24
```
