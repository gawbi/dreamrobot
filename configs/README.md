# configs/ — Dream Labs 공식 실행기 설정 틀

세 파일 모두 틀이다. `여기에-...` 로 시작하는 값(자리표시자)과 `home: null` 을 현장에서 채워야 읽힌다.
모터를 켜는 명령(`robot run`/`up`/`home`)은 로봇을 연결하고 사람이 비상정지 앞에 선 뒤에만 쓴다.

| 파일 | 용도 |
|---|---|
| `so101_2arm.yaml` | 두 팔 SO-101, 기본 모델 `dreamlabs/dream-1-beta` (학습 안 한 모델) |
| `so101_1arm.yaml` | 한 팔 SO-101 (follower_r만). 공용 플랫폼 `/v1/meta` 의 `so101_one_arm` 이 false 면 거부될 수 있다. 카메라는 손목 1 + 고정 1 |
| `rebot_2arm.yaml` | 두 팔 Seeed reBot B601-DM (`body: custom`), 드라이버 `downloads/seeed_rebot/seeed_rebot.py` (처음엔 읽기 전용 `ReadOnlyArm`) |

## 현장에서 채울 값

| 값 | 확인 명령 | 파일 |
|---|---|---|
| 팔 직렬 포트 | `ls -l /dev/serial/by-id/` (일련번호가 같으면 `by-path`) | so101_* (`can_channel`), rebot (by-path) |
| LeRobot 보정 파일 | `lerobot-calibrate --robot.type=so101_follower --robot.port=<포트> --robot.id=left_follower` 후 `~/.cache/huggingface/lerobot/calibration/robots/so101_follower/` 의 json | so101_* (`calibration`) |
| 카메라 | `ls -l /dev/v4l/by-path/`, RealSense는 `rs-enumerate-devices` 의 일련번호를 `serial: "..."` (따옴표) | 전부 (`device` 또는 `serial` 중 하나만) |
| embodiment (`<사용자>/<이름>`) | `python -c "import dream; print([e.name for e in dream.DreamClient().get_embodiments()])"`, 없으면 `dreamcli setup` 의 New | 전부 |
| reBot home | `--dry-run` 로그에 찍힌 각 팔의 쉬는 자세 읽기값(라디안 6개) | rebot_2arm |
| SO-101 home | 패키지 기본 쉬는 자세(`SO101_REST_RAD`)를 이미 넣어 둠. 필요하면 dry-run 읽기값으로 교체 | so101_* |

카메라 이름은 embodiment 의 video 역할과 같아야 한다 (손목은 `wrist_l`/`wrist_r` 고정).

## 실행

```bash
# 1) 먼저: 정책만 돌리고 팔에는 아무것도 쓰지 않는다. 모델이 보는 화면은 http://127.0.0.1:8093
dreamcli robot run --config configs/so101_2arm.yaml --task "pick up the cup" --dry-run --view
# 2) 그다음 실제 (비상정지 앞에 사람)
dreamcli robot run --config configs/so101_2arm.yaml --task "pick up the cup"
```

## 상주 모드와 HTTP (포트 8091)

`dreamcli robot up` 은 `--config` 옵션이 있다 (없으면 `~/.dreamlabs/station.yaml`). `--view`, `--view-port`, `--api-port` 도 된다.

```bash
dreamcli robot up --config configs/so101_2arm.yaml --view
curl -X POST localhost:8091/start -d '{"prompt":"pick up the cup"}'
curl -X POST localhost:8091/prompt -d '{"prompt":"새 지시"}'
curl -X POST localhost:8091/stop      # 팔이 멈추고 그 자리 유지
curl -X POST localhost:8091/home      # 실행 중이 아닐 때만 (실행 중이면 409)
curl localhost:8091/status
dreamcli robot down
```

`GET /status` 필드: state, prompt, checkpoint, action_space, steps, run, chunks, stalls, clamps,
max_ee_speed_requested_m_s, max_ee_speed_m_s, arms(팔별 응답 여부), cameras(카메라별 마지막 프레임 나이 초),
exposure, capture_fps, session_id, last_error, timing, started_at, uptime_s, run_elapsed_s (live 설정 시 live).
**status 에는 이미지가 없다.**

`--view` 페이지(`--view-port`, 기본 8093, 127.0.0.1)의 경로: `GET /trips`(왕복 목록), `GET /trip/<n>`(JSON, `frames` 에
카메라 역할별 base64 JPEG 목록). 이 페이지는 모델 입력만 보여주고, 정책이 호출된 왕복이 있어야 화면이 있다.

## 설정 마법사로 자동 생성

현장에서 `dreamcli setup` (페이지 포트 8092) 을 열면 포트·보정·카메라·home 을 화면으로 확인하고 `~/.dreamlabs/station.yaml` 에 이 틀과 같은 모양으로 저장한다. 저장된 파일을 이 폴더로 복사해 써도 된다.
