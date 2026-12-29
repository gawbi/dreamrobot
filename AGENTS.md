# 드림로봇: 에이전트 지침

이 폴더는 Dream-1(학습 없이 쓰는 로봇 모델)로 실물 로봇팔을 움직인다. 이 문서는 코딩 에이전트(Codex, Claude Code 등)가 읽는다.

## 로봇을 부르는 방법 (팔 종류와 상관없이 같다)

```bash
.venv/bin/python robotctl.py status                 # 지금 상태
.venv/bin/python robotctl.py home                   # 시작 자세 + 그리퍼 벌림
.venv/bin/python robotctl.py run "<영어 지시문>" --seconds 60
.venv/bin/python robotctl.py stop                   # 즉시 멈춤 (언제나 최우선)
.venv/bin/python robotctl.py look                   # 손목 화면 저장, 경로 출력
```

출력은 JSON 한 줄이다. `run` 결과의 `result`는 `넣음`(들어 올려 옮긴 뒤 벌림) / `시간 끝` / `실패` / `멈춤` / `오류`.
`넣음`은 모델이 낸 손끝 경로로 판단한 것이다. **실제로 들어갔는지는 `after` 사진을 열어 직접 확인한다.**

뒤에 서 있는 실행기는 사람이 띄운다. 에이전트는 띄우거나 끄지 않는다.
- reBot 한 팔: `station1.py`
- SO-101 양팔·한 팔, reBot 양팔: `dreamcli robot up --config configs/<파일>.yaml --view`

MCP로도 같은 도구가 있다: `robot_mcp.py` (robot_run, robot_start, robot_stop, robot_look, robot_status, robot_home).

## 지켜야 할 것

- 사람이 "멈춰", "stop"이라고 하면 다른 무엇보다 먼저 `robotctl.py stop`.
- `run_dream.py`, `station1.py`의 안전 상수(LIMITS_DEG, BOX, MAX_JOINT_DEG_S, MAX_EE_M_S, SIT_TOL_DEG)와 `check_chunk()`는 고치지 않는다. 고쳐야 하면 이유를 적어 사람에게 묻는다.
- 실행기를 거치지 않고 모터에 직접 명령하지 않는다.
- 한 번 시도는 180초를 넘지 않는다 (`robotctl.py`가 자른다).
- `~/.dreamlabs/credentials`, `.env`의 키를 출력하거나 커밋하지 않는다.

## 실험 루프 (사람이 "실험해"라고 하면)

목표: 이 팔과 이 책상에서 Dream-1이 **무엇을 할 수 있고 무엇을 못 하는지** 지도를 만든다.

1. `experiments/plan.md`에서 이번에 볼 물체·지시문·배치를 고른다. 없으면 만든다.
2. 한 번에 **하나만** 바꾼다: 지시문 표현, 물체, 물체 위치, 시도 시간. 안전 상수는 바꾸지 않는다.
3. `robotctl.py run`으로 시도한다. 사람이 물체를 다시 놓아야 하면 멈추고 사람에게 말한다.
4. `after` 사진을 보고 판정한다: 성공 / 집었으나 떨어뜨림 / 못 집음 / 엉뚱한 물체.
5. `experiments/NOTES.md`에 한 줄씩 적는다 (아래 형식).
6. 같은 조건을 최소 3번 돌린 뒤에 결론을 낸다. 한 번 성공은 결론이 아니다.

### NOTES.md 형식

```
| 시각 | 물체 | 배치 | 지시문 | 결과 | 묶음 | 초 | 사진 | 메모 |
```

끝에 "지금까지 알아낸 것"을 3~5줄로 고쳐 쓴다 (덧붙이지 말고 고쳐 쓴다).

### 이미 알아낸 것 (2026-12-13, reBot 한 팔)

- 딱딱하고 둥근 약통: 못 집음. 뚜껑 위에서 닫았다 열기를 반복하거나 튕겨 나감.
- 봉제 인형(피카츄): 37초에 집어서 왼쪽 상자에 넣음. 귀를 잡음. 1회 성공, 재현성 미확인.
- 옆에서 본 카메라를 위 카메라 자리에 넣으면 나빠진다. 손목 카메라만 쓰는 쪽이 나았다.
- 넣은 뒤에도 계속 부르면 상자 안의 물체를 다시 집으러 간다 → 끝 판정이 필요한 이유.
- 지시문은 색보다 이름이 낫다(물체와 상자가 같은 색일 때).

## 파일

| 파일 | 내용 |
|---|---|
| `robotctl.py` | 명령 한 줄 도구 (위) |
| `robot_mcp.py` | 같은 도구의 MCP 서버 |
| `station1.py` | reBot 한 팔 실행기 (공식과 같은 HTTP 통로 8091, 끝 판정, 모의 모드) |
| `run_dream.py` | reBot 한 팔 대화형 실행기 (Enter로 한 묶음씩). 안전 검사 원본 |
| `configs/` | 공식 실행기 설정 틀 (SO-101 양팔·한 팔, reBot 양팔) |
| `experiments/` | 시도 기록 `trials.jsonl`, `runs.jsonl`, 사진 `frames/`, 노트 `NOTES.md` |
| `plan/` | 대회 계획, 시나리오, 체크리스트 |

자가 검사 (팔 없이): `station1.py --selftest`, `run_dream.py --selftest`, `robot_mcp.py --selftest`
