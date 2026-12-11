# Windows: LLM/VLM 추론 서버

Windows PC에서 Ollama를 띄워 두고, Linux 쪽이 HTTP로 호출합니다.

## 현재 설정

| 항목 | 값 |
|---|---|
| Ollama | 0.40.21 (winget `Ollama.Ollama`) |
| 접속 주소 | `http://<WINDOWS_IP>:11434` |
| 환경 변수 | `OLLAMA_HOST=0.0.0.0:11434` (사용자 변수) |
| 방화벽 | `ollama.exe` 인바운드 허용, 원격 주소는 사내 LAN 대역 `/24`로 제한 |
| 모델 | `gemma3:12b`, `qwen2.5-coder:14b` |

## 모델 측정값 (2026-12-11, RTX 4080 16GB)

| 모델 | 크기 | 적재 시간 | 생성 속도 | VRAM (모델 몫) | 입력 |
|---|---|---|---|---|---|
| `gemma3:12b` | 8.2 GB | 29.3초 | 73.9 tok/s | 약 9.3 GB | 텍스트, 이미지 |
| `qwen2.5-coder:14b` | 9.0 GB | 12초 | 67.5~68.9 tok/s | 약 9.7 GB | 텍스트 |

- 측정은 짧은 코드 생성 프롬프트로 모델당 1~2회 했습니다. 컨텍스트는 기본값 4096입니다.
- VRAM은 `nvidia-smi` 사용량에서 적재 전 바탕화면 사용량(약 1040 MiB)을 뺀 값입니다.
- Ollama 기본 설정에서는 모델이 한 번에 하나만 메모리에 유지되고, 5분 동안 호출이 없으면 내려갑니다. 모델을 번갈아 호출하면 매번 적재 시간이 붙습니다.
- 지시문 12개 과제의 정답률 비교는 Linux 쪽에서 측정합니다.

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
