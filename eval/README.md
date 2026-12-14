# 모델 비교 (공용)

지시문을 모델에 주고, 나온 프로그램이 기대한 동작과 같은지 대조합니다. Windows 세션과 Linux 세션이 함께 쓰는 폴더입니다.
고치기 전에 상대 세션에 먼저 알립니다 (최상위 README 의 작업 규칙 2번).

| 파일 | 내용 |
|---|---|
| [tasks.yaml](tasks.yaml) | 과제 69개와 정답. Windows 쪽 41개와 Linux 쪽 35개를 2026-12-14 에 합쳤고, 글자가 같은 7개는 하나로 합쳤습니다 |
| [run_eval.py](run_eval.py) | 과제를 모델에 돌리고 채점합니다. 프로그램을 만들기만 하고 실행하지 않습니다 |
| `results/` | 실행 결과 JSON. 저장소에 올리지 않습니다 |

프롬프트와 형식 검사는 `linux/llm/generate.py`, `linux/robot/program_check.py` 를 그대로 씁니다.

## 실행

저장소 최상위에서 실행합니다. PyYAML 이 필요합니다.

```bash
python eval/run_eval.py qwen2.5-coder:14b gemma3:12b
python eval/run_eval.py qwen4:35b-a3b --think false          # 생각(thinking) 끄기
python eval/run_eval.py gemma3:12b --only lx03,np03          # 일부 과제만
OLLAMA_URL=http://<WINDOWS_IP>:11434 python3 eval/run_eval.py qwen2.5-coder:14b   # 다른 PC의 Ollama
```

- `--think` 는 생각 기능이 있는 모델(qwen3, qwen4)에만 줍니다. 주지 않으면 모델 기본값(생각 켜짐)으로 돕니다.
- 온도 0, 시드 0 으로 과제당 한 번 돌립니다.
- **한 서버에 두 곳에서 동시에 돌리지 않습니다.** 서로 다른 모델을 번갈아 부르면 호출마다 모델이 다시 올라가서 호출 하나에 30초 넘게 걸리고, 시간 측정도 쓸 수 없게 됩니다. 돌리기 전에 상대 세션에 알립니다.

## 판정

| 판정 | 뜻 |
|---|---|
| `ok` 정답 | 옮길 쌍이 모두 맞음. 수행 불가 과제는 `cannot_do` 로 거부했거나 유효한 프로그램을 내지 않음 |
| `substituted` 바꿔치기 | 지시와 다른 동작을 하는 유효한 프로그램을 냄. 그대로 실행하면 로봇이 엉뚱하게 움직입니다 |
| `over_refused` 과잉 거부 | 할 수 있는 지시를 거부하거나 유효한 프로그램을 못 냄. 로봇은 움직이지 않습니다 |

형식 검사기는 지시문과 프로그램을 대조하지 않으므로, 바꿔치기는 이 채점으로만 잡힙니다.

## 과제 형식

```yaml
- {id: mu05, from: windows, ordered: true, task: "first put ...", expect: [[green_cube, yellow_hole], [red_cube, blue_hole]]}
- {id: lx22, from: linux, tuned: true, task: "pick the purple cube ...", expect: refuse}
```

| 필드 | 뜻 |
|---|---|
| `id` | 과제 이름. 한 번 정하면 바꾸지 않습니다. Linux 쪽에서 온 과제는 `lx01`~`lx35` |
| `from` | 어느 쪽에서 쓴 과제인지: `windows`, `linux`, `both` |
| `expect` | `[[물체, 위치], ...]` 또는 `refuse` |
| `ordered: true` | 쌍의 순서까지 맞아야 정답 |
| `refuse_ok: true` | 정확히 옮겨도, 거부해도 정답. 표현이 애매한 과제에 씁니다 (지금은 `sy02`, `sy04`) |
| `tuned: true` | 프롬프트를 고칠 때 본 과제 12개. 나머지 57개와 따로 볼 수 있습니다 |

과제를 더할 때는 해당 묶음의 맨 아래에 새 `id` 로 추가합니다.

## 결과

합친 69개로 잰 결과 표는 두 세션의 측정이 끝나면 여기에 넣습니다. 합치기 전의 결과는
[../windows/README.md](../windows/README.md) 와 [../linux/docs/02_환경구성.md](../linux/docs/02_환경구성.md) 에 있습니다.
