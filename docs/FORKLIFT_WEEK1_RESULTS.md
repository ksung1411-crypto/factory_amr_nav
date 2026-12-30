# 지게차 확장 1주차 검증 결과

**담당** 성민  
**계획 기간** 2026-12-21~12-27  
**최신 시험** 2026-12-23, Gazebo 통합 시뮬레이션

## 12/22 기준 시험 · 정상 반출과 복귀

보행자를 끈 통합 실행에서 파란 상자 1개를 적재한 팔레트로 **인양 → 출고장 O1 이동 → 하역 → 대기점 복귀**를 완료했다.

| 검증 항목 | 결과 |
|---|---|
| 인양과 운반 | 지게차가 파란 팔레트를 인양해 상자와 함께 O1 하역장으로 운반했다. |
| O1 하역 | 서쪽으로 향하는 하역선에 진입해 팔레트를 내려놓았다. 하역 직전 팔레트 중심 오차는 **0.7 cm**, 방향 오차는 로그 표시 기준 **0.0°**였다. |
| 대기점 복귀 | 복귀 통로에서 남쪽으로 더 직진한 뒤 전진하면서 왼쪽으로 진입했다. 포크가 동쪽을 향한 상태에서 제자리 회전 없이 서쪽 대기점까지 직선 후진했다. 기록상 후진 중 방향 오차는 최대 **3.2°**, 최종 위치 오차는 **0.7 cm**였다. |
| 재고와 작업 상태 | 교체 팔레트가 확인됐고 파랑 재고가 **1 → 0**으로 갱신됐다. 반출 관리자는 **`DONE`**을 발행했다. |

이전 시험에서는 하역·복귀 구간에서 Gazebo 실제 위치와 지도 위치가 크게 벌어졌다. Gazebo 공장 지게차의 모델 위치와 같은 시각의 오도메트리를 사용해 `map → odom`을 맞춘 뒤 위 경로로 재시험했다. 이번 결과는 **파란 팔레트 1개의 Gazebo 왕복**을 검증한 것이다.

### 영상과 로그

로컬 시험 결과는 `experiments/videos/week1_forklift/blue_curve_reverse.6bcoEz/`에 보관한다. 해당 폴더는 Git에서 제외된다.

| 자료 | 확인 위치 |
|---|---|
| `blue_roundtrip_overview.webm` | **6:55~7:06** 전진과 왼쪽 진입, **7:06~7:37** 직선 후진 |
| `launch.log` | 1435행 하역 직전 오차, 1561행 후진 복귀 완료 및 위치 오차 |
| `events.jsonl` | 76행 파랑 재고 1, 474행 재고 0, 476행 `DONE` |
| `tf_compare.jsonl` | Gazebo 실제 위치, Nav2 지도 좌표, 오도메트리의 시계열 |

## 별도 보행자 시험

보행자를 켠 기존 시험에서는 **전방 카메라 사람 검출 → 감속·정지 → 정지 해제 후 주행 재개**를 확인했다. 기록 시각 약 **81.4초**에 안전 정지가 켜졌고, **81.6초**에 최종 속도 명령이 **0 m/s**, **84.6초**에 오도메트리 실측 속도가 **0 m/s**로 기록됐다. **88.3초**에 안전 정지가 해제된 뒤 주행을 재개했다. 이 실행은 O1 정렬 전에 종료됐다.

센서·주행 기록을 대조할 때는 라이다 입력 `/scan`, 실측 속도 `/odom`, 안전 정지 `/safety/stop`, 지게차로 보내는 최종 명령 `/cmd_vel`을 사용한다. 별도 보행자 시험의 원본 기록은 `experiments/videos/week1_forklift/pedestrian_events.jsonl`에 있다.

## 12/23 별도 시험 · 하중·사람 감지 속도 제한 검증

[구현 커밋 `a81d36d`](https://github.com/ksung1411-crypto/factory_amr_nav/commit/a81d36d)에서 `cmd_vel_gate`가 하중 및 사람 감지 제한을 합쳐 `/speed_limit`과 최종 `/cmd_vel`에 적용한다. Gazebo에서 시험 모드는 `ros2 launch forklift_navigation sim_nav.launch.py merge_speed_limits:=true`로 켠다. 사람 감지 신호가 만료되면 최종 명령을 0으로 보내고 반출 미션은 새 유효 신호를 받을 때까지 일시 정지한다.

| 시험 | 결과 |
|---|---|
| ROS 2 시험 입력 | 하중 60%와 사람 감지 30%를 넣으면 30%가 적용됐다. 하중 입력 만료 시 40%, 사람 감지 입력 만료나 안전·비상정지 시 최종 명령 0 m/s를 확인했다. 새 입력 수신 시 복구했다. |
| Gazebo 정상 왕복 | 보행자를 끄고 가짜 하중 60%, 사람 감지 제한 없음으로 파란 상자 1개를 실어 O1 하역과 직선 후진 복귀를 완료했다. `DONE`, 재고 1 → 0, 복귀 위치 오차 0.7 cm를 확인했다. Nav2 실측 최고 0.60 m/s, 반출 후진 실측 최대 0.30 m/s였다. |
| Gazebo 20% 별도 직선 시험 | 하역과 복귀 후 빈 지게차를 대기점 직선 구간에서 시험했다. 전진·후진 입력 ±0.30 m/s가 최종 명령과 오도메트리 모두에서 ±0.20 m/s로 제한됐다. |

12/23 **11:35~11:44 KST**에 12/22 기준 시험과 별도로 실행했다. 하중 제한 60%를 추가한 상태에서 O1 하역과 대기점 복귀를 완료했다. 하역 직전 중심 오차는 **0.8 cm**였다. 대기점 오차는 두 실행에서 각각 측정했고, 로그의 소수점 첫째 자리 표시값이 둘 다 **0.7 cm**였다. 복귀는 남쪽으로 더 전진하고 왼쪽으로 진입해 포크를 동쪽으로 맞춘 뒤, 대기점까지 서쪽으로 직선 후진하는 경로였다.

정렬 중 시험용 사람 감지 입력이 잠시 끊겨 약 0.3초 일시 정지했다. 입력이 돌아온 뒤 정렬부터 재개해 왕복을 마쳤다. 이 실행은 속도·상태 로그를 기록했다.

### 12/23 실행 근거

원본 로그는 시험 PC의 `/tmp/forklift-full-limit.Z4dgEG/`에 있다. Git에서 확인할 수 있도록 핵심을 아래에 옮겼다.

| 원본 | 확인 위치와 기록 |
|---|---|
| `launch.log` | 1358행 사람 감지 제한 수신 대기, 1519행 하역 중심 오차 0.8 cm, 1657행 후진 복귀 중심 오차 0.7 cm |
| `events.jsonl` | 4행 파랑 재고 1, 20행 재고 0, 21행 `DONE`, 24·25행 20% 직진·후진 시험 위치 |
| `results.log`, `telemetry.jsonl` | 전체 반출 최고 절대 속도 0.60 m/s, 20% 별도 전진·후진 시험에서 요청 0.30 m/s → 최종 명령과 오도메트리 0.20 m/s |

### 같은 조건으로 재실행

아래 명령은 ROS Jazzy 및 프로젝트 빌드가 준비된 **Gazebo 전용 시험 환경**에서 사용한다. 각 터미널에서 저장소 루트로 이동한 뒤 공통 환경을 설정한다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=161 GZ_PARTITION=forklift_full_limit_check
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
trial_dir="$(mktemp -d /tmp/forklift-full-limit.XXXXXX)"
echo "$trial_dir"
```

두 번째 터미널에서는 새 폴더를 생성하는 대신 첫 터미널이 표시한 경로를 `trial_dir`에 넣는다.

```bash
# 터미널 1 · Gazebo, 병합 모드와 분류 셀
ros2 launch "$PWD/experiments/forklift_speed_limit/trial.launch.py" \
  >"$trial_dir/launch.log" 2>&1

# 터미널 2 · 가짜 입력과 반출 요청
set -o pipefail
python3 -u experiments/forklift_speed_limit/probe.py "$trial_dir/record" \
  | tee "$trial_dir/results.log"
```

[시험 런치](../experiments/forklift_speed_limit/trial.launch.py)는 보행자와 실제 사람 감지 노드를 끄고 병합 모드를 켠다. [입력 스크립트](../experiments/forklift_speed_limit/probe.py)는 `percentage=true`로 하중 60%와 사람 감지 0%를 약 10 Hz로 반복 발행한다. `/sort_manager/start`에 1개 분류를 요청하고 재고 1을 확인한 뒤 `/sort_manager/fetch_blue`를 호출한다. `DONE`과 재고 0 검사 뒤 빈 지게차를 대기점 직선에서 20%로 시험하고, `record/` 아래에 이벤트와 속도 샘플을 기록한다.

실제 하중 노드를 연결할 때는 새 Gazebo 실행에서 가영님의 하중 런치를 같은 ROS 도메인으로 시작하고, 하중 노드의 `/speed_limit` 직접 remap을 끈 상태로 아래 명령을 사용한다.

```bash
set -o pipefail
python3 -u experiments/forklift_speed_limit/probe.py "$trial_dir/record-live-load" --external-load \
  | tee "$trial_dir/results-live-load.log"
```

`--external-load`에서는 시험용 사람 감지 제한을 유지하고, `/forklift/limit/load`는 실제 하중 노드에서 받는다. 빈차 → 적재 → 하역 후 빈차의 하중 제한과 병합된 제한을 `events.jsonl`에서 비교한다.

## 12/28 실제 하중 왕복과 웹 관제 검증

### 실제 하중을 연결한 파란 팔레트 반출

[하중 발행 PR #9](https://github.com/ksung1411-crypto/factory_amr_nav/pull/9)의 하중 노드를 Gazebo 반출에 연결했다. 대기점 출발 시험은 인양 전에 중단돼, 진단 재시험은 파란 팔레트의 기존 진입 대기점에서 시작했다. 인양 전에는 시험용 속도 상한을 적용했고, 적재를 감지한 뒤 그 상한을 해제했다.

| 확인 항목 | 결과 |
|---|---|
| 인양과 운반 | 팔레트 15 kg과 상자 1 kg으로 하중 16 kg이 발행됐고, 적재 제한 60%가 적용됐다. |
| 하역 | O1에서 하역했다. 하역 직전 중심 오차는 0.7 cm였고, 팔레트 분리 후 하중 0 kg과 하중 제한 해제를 확인했다. |
| 복귀와 재고 | 기존 복귀 경로로 대기점에 복귀했다. 최종 중심 오차 약 0.7 cm, 파랑 재고 1 → 0, `DONE`을 확인했다. 진입 대기점부터 반출 미션 완료까지 274초였다. |
| 복귀 중 신호 | `/bond`의 `collision_monitor` 신호 최대 관측 경과 시간 0.153초, `/scan` 0.414초, `/clock` 0.046초였다. 복귀 구간 표본 294건의 관측값이다. |

이전 시험에서는 하역 후 복귀 중 `collision_monitor`의 하트비트가 4초 동안 수신되지 않아 Nav2가 주행을 중단했다. 이번 재시험에서는 재현되지 않았으며, 이전 신호 누락의 원인은 미확정이다.

영상과 로그는 시험 PC의 `experiments/videos/pr10_return_diagnostics/`에 있다. `real_load_dispatch.mp4`는 전체 재시험 영상이고, `nav_summary.log`, `nav_telemetry.jsonl`, `probe/events.jsonl`에서 신호와 재고 변화를 확인할 수 있다.

### 웹 관제 사람 감지 패널

[웹 관제 PR #10](https://github.com/ksung1411-crypto/factory_amr_nav/pull/10)의 `cdfc6ae`를 별도 환경에서 검증했다. 실제 Gazebo 전방 영상과 안전 모니터 경보가 `index.html`의 사람 감지 패널에 표시됐다. 거리 2.14 m와 감속 30% 경보를 확인했다.

- ROS 서버를 먼저 켠 경우, 페이지를 먼저 연 경우, 연결을 끊고 다시 연결한 경우에 `/safety/alert` 구독은 각각 연결당 한 번이었다.
- 재연결 뒤 시험 경보 한 건을 발행하자 이력에 한 줄이 표시됐다. Gazebo만 종료하자 웹 연결을 유지한 상태에서 `영상 수신 끊김`이 표시됐다.
- `person-preview.html`은 통합 시연까지 개발용으로 유지한다.

브라우저 로그와 화면 캡처는 시험 PC의 `experiments/videos/pr10_web_check/`에 있다.

## 12/29 대기점 출발 실제 하중 왕복

`da7a1af`에서 [시험 런치](../experiments/forklift_speed_limit/trial.launch.py)와 `load.launch.py`를 함께 켜고 `probe.py --external-load`로 상자 1개를 실은 파란 팔레트를 1회 반출했다. 기본 대기점에서 출발해 O1에 하역하고 복귀했으며, 186초 만에 `DONE`으로 끝났다.

| 구간 | 하중 | `/forklift/limit/load` | 병합된 `/speed_limit` | 최고 속도 (최종 명령·오도메트리) |
|---|---|---|---|---|
| 인양 전 이동·정렬 | 0 kg | 0 (제한 없음) | 0 (제한 없음) | 1.00 m/s |
| 인양 → 운반 → 하역 | 16 kg (팔레트 15 + 상자 1) | 60% | 60% | 0.60 m/s |
| 하역 후 복귀 | 0 kg | 0 (제한 없음) | 0 (제한 없음) | 1.00 m/s |

- 팔레트가 붙어 있는 동안 `/forklift/load`는 16 kg을 유지했고 `측정 불가`는 나오지 않았다.
- 하역 직전 중심 오차는 0.6 cm, 대기점 복귀 중심 오차는 0.7 cm였다. 파랑 재고는 1 → 0이 됐다.
- O1로 가는 중 Nav2가 `RegulatedPurePursuitController detected collision ahead!`에 이어 `Controller patience exceeded`로 경로 추종을 한 번 중단했다. 약 2.4초 뒤 복구 동작을 거쳐 다시 출발했다. 원인은 확인하지 않았다.
- `probe.py`는 성공 메시지를 출력한 뒤 종료 과정에서 세그폴트(종료 코드 139)가 났다. 기록 파일은 모두 저장됐고 원인은 확인하지 않았다.

**확인하지 않은 범위:** 실제 사람 감지 노드는 끄고 사람 감지 제한은 시험용 0(제한 없음)을 넣었으므로, 두 제한이 겹치는 경우는 시험하지 않았다. `측정 불가` 40% 제한도 주행 중에 나오지 않았다([12/30 시험](#1230-운반-중-하중-노드-재시작)에서 확인). 적재 중 직진 구간의 명령은 0.30 m/s 이하여서 60% 제한이 이 구간의 속도를 낮추는지는 알 수 없다.

로그는 시험 PC의 `experiments/videos/load_limit_1229/`에 있다. 제한 변화는 `record/events.jsonl`, 속도는 `record/telemetry.jsonl`, 하중은 `load_state.csv`에서 확인할 수 있다.

## 12/30 운반 중 하중 노드 재시작

12/29와 같은 구성(상자 1개를 실은 파란 팔레트, 기본 대기점 출발, `probe.py --external-load`)으로 1회 왕복했다. O1로 달리는 중에 하중 노드를 끄고 6초 뒤 다시 켜서, 주행 중 `측정 불가` 40% 제한을 확인했다. 시험 코드는 12/29의 `da7a1af`와 같고, 반출 시작부터 202초 만에 `DONE`으로 끝났다.

| 구간 | 하중 상태 | 병합된 `/speed_limit` | 최고 속도 (최종 명령 · 오도메트리) |
|---|---|---|---|
| 인양 전 이동·정렬 | 빈차, 0 kg | 0 (제한 없음) | 1.00 · 1.00 m/s |
| 인양 → 노드 종료 | 적재, 16 kg | 60% | 0.60 · 0.60 m/s |
| 노드 종료 → 재시작 | 수신 없음 | 40% (`cmd_vel_gate`의 만료 처리) | 0.40 · 0.40 m/s |
| 재시작 → 하역 | `측정 불가` (상자 무게 모름) | 40% | 0.40 · 0.40 m/s |
| 하역 후 복귀 | 빈차, 0 kg | 0 (제한 없음) | 1.00 · 1.00 m/s |

- 노드가 종료되고 약 0.5초 뒤 제한이 60% → 40%로 바뀌었고, 약 0.2초 더 지나 오도메트리도 0.60 → 0.41 m/s 이하로 내려갔다. 표의 0.40 m/s는 이 감속이 끝난 뒤의 값이다.
- 다시 켠 노드는 Gazebo 위치로 포크 위의 `pallet_blue_0`을 찾았다. 들기 직전 상자 무게는 알 수 없으므로 `측정 불가`를 발행했고, 하역하자 빈차로 돌아왔다. 종료부터 하역까지 제한은 40%로 유지됐다.
- 하역 직전 중심 오차는 0.6 cm, 대기점 복귀 중심 오차는 0.7 cm였다. 파랑 재고는 1 → 0이 됐다.
- `collision ahead` 경고는 이번에도 나왔지만 `Controller patience exceeded`로 이어지지는 않았다.
- `probe.py`는 이번에도 성공 메시지를 출력한 뒤 세그폴트로 끝났다. 기록 파일은 모두 저장됐고 원인은 확인하지 않았다.

**확인하지 않은 범위:** 1회 시험이다. 사람 감지 노드는 끄고 시험용 0을 넣어, 두 제한이 겹치는 경우는 시험하지 않았다. 적재 중 직진 구간의 명령은 0.30 m/s 이하여서 하중 제한이 이 구간의 속도를 낮추는지는 여전히 알 수 없다. 노드는 켜져 있는데 `pallet_weights`만 끊기는 경우와 빨간 팔레트도 시험하지 않았다.

로그와 시험 스크립트(`run.py`)는 시험 PC의 `experiments/videos/load_unknown_1230/`에 있다.

## 후속 확인

- **전방 RGB 수신율** — `RELIABLE`, 큐 깊이 1을 적용했다. 적용 후 가영님 12/23 시험에서는 입력 2.7 Hz와 자세추정 출력 2.4 Hz가 기록됐다. RTF(실시간 대비 시뮬레이션 속도)가 0.1~0.4였으므로, 실시간에 가까운 조건에서 입력 수신율과 출력률을 각각 다시 측정한다. [RGB 수정 커밋](https://github.com/ksung1411-crypto/factory_amr_nav/commit/6f560c4)
- **공용 데모 통합** — 기본 대기점 출발부터 반출·복귀까지 실행하면서 실제 하중과 웹 관제 표시를 한 번에 확인한다. [공동 합의안](FORKLIFT_EXPANSION_DESIGN.md#1주차-공동-합의안--합의-완료)
