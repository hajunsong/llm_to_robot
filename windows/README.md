# Windows: LLM/VLM 추론 서버

Windows PC에서 Ollama를 띄워 두고, Linux 쪽이 HTTP로 호출합니다.

## 현재 설정

| 항목 | 값 |
|---|---|
| Ollama | 0.40.21 (winget `Ollama.Ollama`) |
| 접속 주소 | `http://<WINDOWS_IP>:11434` |
| 환경 변수 | `OLLAMA_HOST=0.0.0.0:11434` (사용자 변수) |
| 방화벽 | `ollama.exe` 인바운드 허용, 원격 주소는 사내 LAN 대역 `/24`로 제한 |
| 모델 | `gemma3:12b` (텍스트와 이미지 입력, 내려받는 중) |

모델은 환경 확인용 출발점입니다. 로봇 프로그램 생성에 맞는 모델은 비교해서 정합니다.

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
