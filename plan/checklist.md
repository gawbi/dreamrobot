# 12-15 현장 체크리스트

## 전날까지 (12-14)

- [ ] 주최 측 메일(bong@team-attention.com): 사전 코드 허용, 대여 팔 기종·대수, 카메라 제공 여부
- [ ] 선배(김현우 대표, 트랙 1 심사)께 연락: 대회 나간다, reBot은 안 가져간다
- [ ] Codex CLI 설치·로그인, 사용 한도 확인 (`npm i -g @openai/codex`, `codex login`)
- [ ] Claude Code 로그인 확인
- [ ] 휴대폰 테더링으로 노트북 연결해 보기, 그 상태로 Dream API 호출 1회 (`.venv/bin/python test_call.py`)
- [ ] SO-101 한 세트로 공식 실행기 한 번 돌려 보기 (보정 → 설정 채우기 → `--dry-run --view`)
- [ ] 자가 검사 전부 통과: `station1.py --selftest`, `run_dream.py --selftest`, `robot_mcp.py --selftest`
- [ ] Dream API 키 새로 발급해 교체 (지금 키는 대화 기록에 남았다)

## 짐

| 물건 | 메모 |
|---|---|
| 노트북, 충전기, 멀티탭 | |
| **멀티포트 USB 허브 (전원 공급형)** | 현장 대여 불가. 카메라 3대 + 팔 2대 |
| RealSense D435 + USB3 케이블 | 대여 팔에 카메라가 없을 때 |
| 다이소 USB 카메라, 웹캠 | 위 카메라 예비 |
| 내 SO-101 세트(팔로워·리더, 전원, 케이블) | 대여 문제 대비 |
| 말랑한 물체 3~4개 (피카츄 포함), 낮은 상자·바구니 2개 | 물체와 상자 색을 다르게 |
| 단색 천 (책상 배경) | 카메라가 물체를 잘 구분하게 |
| 테이프, 케이블 타이, 가위 | 카메라 고정 |
| 휴대폰 | 테더링, 영상 녹화 |

## 현장 세팅 순서 (10:30~)

### 공통
1. 팔 전원 스위치를 손 닿는 곳에 둔다 (물리 정지 수단. 끊으면 팔이 내려앉으니 높이 든 상태면 손으로 받친다)
2. `ls -l /dev/serial/by-id/` 로 팔 포트, `rs-enumerate-devices` / `ls /dev/v4l/by-id/` 로 카메라 확인
3. 테더링 상태에서 `test_call.py` 1회

### A. SO-101 양팔 (가장 유력)
1. 보정 파일 확인. 없으면 팔마다 `lerobot-calibrate` (configs/README.md 명령 그대로)
2. `configs/so101_2arm.yaml` 의 자리표시자 채우기 (포트, 보정 파일, 카메라)
   - 또는 `dreamcli setup` 마법사로 새로 만들기
3. `dreamcli robot run --config configs/so101_2arm.yaml --task "..." --dry-run --view` → http://127.0.0.1:8093 에서 모델이 보는 화면 확인
4. 실제 실행: `dreamcli robot up --config configs/so101_2arm.yaml --view`
5. `robotctl.py status` → `home` → `run "..." --seconds 60`

### B. SO-101 한 팔
- 공용 플랫폼은 지금 한 팔이 꺼져 있다(`so101_one_arm: false`). 현장 플랫폼에서 켜져 있으면 `configs/so101_1arm.yaml`
- 한 팔은 손목 + 위 카메라 두 대가 필수
- 꺼져 있으면: 주최 측(Dream Labs)에 켜 달라고 요청, 안 되면 양팔 설정에 한 팔만 써서 지시문으로 한쪽만 움직이게

### C. reBot 한 팔 (집에서 검증한 구성)
- `.venv/bin/python station1.py` → `robotctl.py ...` 그대로

### D. reBot 양팔
- `configs/rebot_2arm.yaml` (예시 드라이버). 먼저 `ReadOnlyArm`으로 `--dry-run`, 확인 뒤 `Arm`으로

## 시간표 (최소판 우선)

| 시각 | 할 일 | 끝났다는 기준 |
|---|---|---|
| 10:30~11:30 | 세팅 (위 순서) | `robotctl.py run` 1회가 끝까지 돈다 |
| 11:30~13:30 | 랍스터 룰. 에이전트가 시나리오 코드를 짜는 동안 사람은 물체·배치 시험 지시만 | 최소판 시연이 1회 성공 |
| 13:30~14:30 | 반복 시험, 성공률 기록 (`experiments/NOTES.md`) | 같은 조건 3회 이상 |
| 14:30 | **결정**: 확장판이 2회 연속 재현되면 넣고, 아니면 최소판으로 간다 | |
| 14:30~15:30 | 포스터, 시연 순서 연습, 성공 영상 녹화 | 15:30 제출 |

## 막혔을 때

| 증상 | 대처 |
|---|---|
| 대여 팔이 늦게 나옴 | 내 SO-101로 시작 |
| 카메라가 안 잡히거나 끊김 | 허브 포트 나누기, D435는 컬러만·낮은 해상도 |
| Wi-Fi 느림, 세션 자주 끊김 | 테더링. 실행기가 끊기면 새 세션을 연다 |
| 모델이 엉뚱하게 움직임 | 지시문을 짧게(동사 하나), 물체를 말랑하고 큰 것으로, 배경 단색 |
| 넣은 뒤 다시 집으러 감 | 끝 판정 확인 (`robotctl.py`는 --view 필요) |
| 팔이 이상하게 튐 | 즉시 `robotctl.py stop`, 안 되면 전원. 영점 확인 |
