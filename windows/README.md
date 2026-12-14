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

## 모델 비교 (과제 41개, 2026-12-14)

[bench/tasks.yaml](bench/tasks.yaml) 의 과제 41개(수행 가능 25, 수행 불가 16)를 이 PC 의 Ollama 에 직접 돌렸습니다.
프롬프트와 형식 검사는 `linux/llm/generate.py`, `linux/robot/program_check.py` 를 그대로 쓰고,
[bench/run_bench.py](bench/run_bench.py) 가 생성된 프로그램을 과제의 정답과 대조합니다. 프로그램을 만들기만 하고 실행하지 않습니다.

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
- `qwen4:35b-a3b` 의 생각 수준은 이 스크립트에서는 `--think`, Linux 쪽 `generate.py` 에서는 `OLLAMA_THINK` 환경변수로 정합니다. 주지 않으면 모델 기본값(생각 켜짐)으로 돕니다.

### Linux 쪽 과제 35개와 견주면

Linux 세션이 [../linux/eval/tasks.yaml](../linux/eval/tasks.yaml) 의 과제 35개를 같은 서버에 돌린 결과(2026-12-14)와 나란히 놓으면 이렇습니다.

| 모델 | Windows 41개: 정답 / 위험한 오답 | Linux 35개: 정답 / 바꿔치기 |
|---|---|---|
| `qwen2.5-coder:14b` | 38/41 / 2 | 33/35 / 0 |
| `gemma3:12b` | 41/41 / 0 | 31/35 / 2 |
| `qwen4:35b-a3b`, 생각 끔 | 40/41 / 1 | 34/35 / 0 |
| `qwen4:35b-a3b`, 모델 기본값 | 41/41 / 0 | 35/35 / 0 |

- `qwen2.5-coder:14b` 와 `gemma3:12b` 는 과제 세트에 따라 순위가 뒤집힙니다. 어느 쪽이 더 안전한지는 이 두 표로 정할 수 없습니다.
- 두 세트 모두에서 틀린 것이 없는 구성은 `qwen4:35b-a3b` 모델 기본값(생각 켜짐) 하나입니다. 다만 과제당 한 번씩 돌린 결과입니다.
- 두 세트를 하나로 합쳐 같은 조건으로 다시 재는 일이 남아 있습니다.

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
