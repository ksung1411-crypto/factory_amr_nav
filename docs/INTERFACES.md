# ROS 2 인터페이스 정의 (초안)

> 공동 소유. `src/factory_interfaces`에 그대로 옮긴다. 바꿀 때는 둘이 합의하고 DECISION.md에 기록.
> 1일차에 이 초안을 확정하고 빈 노드끼리 메시지가 오가는지부터 확인한다(목업 우선).
>
> ✅ 2026-12-01 `src/factory_interfaces` 패키지로 만들었다(아래 코드 블록에서 그대로 생성, Python·C++ 빌드 확인).
> 사용: `from factory_interfaces.msg import Inventory` / `#include "factory_interfaces/msg/inventory.hpp"`

## 1. 메시지 (`factory_interfaces/msg`)

```text
# BoxDetection.msg — 비전 → 분류 관리자
std_msgs/Header header          # frame_id = "world"
string color                    # BLUE | RED | GREEN | YELLOW | UNKNOWN
geometry_msgs/Point position    # 상자 윗면 중심 [m]
float32 yaw                     # 상자 긴 변(200 mm) 방향 [rad], 0 ~ π로 정규화 (집게 파지에 필수)
float32 confidence              # 0~1
int32 track_id                  # 객체 추적 ID (같은 상자는 같은 ID)
geometry_msgs/Vector3 velocity  # 상자 속도 [m/s] (벨트 방향 −y, 약 0.1)
builtin_interfaces/Time eta     # 추적 구간 진입 예상 시각
# header.stamp = 촬영 시각. 받는 쪽은 (현재 시각 − stamp) × velocity 만큼 위치를 보정

# Inventory.msg — 분류 관리자 → 모두 (변화 시 + 1 Hz)
std_msgs/Header header
uint32[4] counts                # [BLUE, RED, GREEN, YELLOW] 순서 고정
bool[4] reserved                # 반출 진행 중인 구역
bool[4] pallet_present          # 구역에 팔레트가 놓여 있는지 (새 팔레트 스폰 시 true)
uint32 outbound_free            # 출고장 남은 칸 수 (처음 4)
uint32 unsorted                 # 미분류(불량함으로 흘려보낸) 상자 수
uint32 conveyor_stops           # 폴백으로 컨베이어를 멈춘 횟수
string sort_state               # IDLE | RUNNING | STOPPED_FALLBACK | PAUSED | DONE
uint32 processed
uint32 target

# SafetyAlert.msg — 안전 모니터 → 관제 GUI, 업무 화면
std_msgs/Header header
uint8 LEVEL_INFO=0
uint8 LEVEL_CAUTION=1
uint8 LEVEL_DANGER=2
uint8 level
string type                     # PERSON_NEAR | PERSON_ON_PATH | PERSON_FALLEN | ESTOP
float32 distance                # [m], 모르면 -1
string message                  # 화면 표시용 한국어 문장
```

## 2. 서비스 (`factory_interfaces/srv`)

```text
# StartSorting.srv — 업무 화면 → 분류 관리자
uint32 target_count             # 지정 수량 N
---
bool accepted
string message

# (std_srvs/Trigger 사용) /sort_manager/pause, /sort_manager/resume, /sort_manager/stop

# SpawnPallet.srv — 지게차 내부용: 반출 미션(FetchZone 서버) → 팔레트 스포너 (/forklift/spawn_pallet)
# 반출하는 팔레트가 구역을 벗어난 뒤 같은 자리에 빈 팔레트(다음 세대)를 만든다. D-107 규칙 2~4
string color                    # BLUE | YELLOW | RED | GREEN
---
bool success
string pallet_name              # 새로 만든 팔레트 이름 (예: pallet_blue_1). 실패 시 빈 문자열
string message                  # 실패 이유 (화면 표시용 한국어 문장)
```

## 3. 액션 (`factory_interfaces/action`)

```text
# PickPlace.action — 분류 관리자 → 로봇팔
string color                    # UNKNOWN은 보내지 않음 (컨베이어 끝 불량함으로 흘려보냄)
int32 track_id
geometry_msgs/Point pick_position   # stamp 시점 위치
builtin_interfaces/Time stamp       # pick_position을 잰 시각
geometry_msgs/Vector3 belt_velocity # 이 속도로 위치를 앞으로 계산하고 같은 속도로 따라가며 집음
bool stop_and_pick                  # true = 폴백 (컨베이어 정지 상태에서 집기)
float32 pick_yaw                # 비전이 준 회전각 → 손목 회전
uint8 slot_index                # 팔레트 칸 번호 0~11 (1단 0~5, 2단 6~11, 분류 관리자가 지정)
---
bool success
string error                    # PLAN_FAILED | MISSED_WINDOW | GRASP_FAILED | SLIPPED | SLOT_FULL | TIMEOUT ...
---
string stage                    # WAIT_INTERCEPT | SYNC_DESCEND | CLOSE | LIFT | MOVE | PLACE | OPEN | RETURN

# FetchZone.action — 에이전트(업무 화면) → 지게차
string color
---
bool success
uint32 delivered_count
string error
---
string stage                    # TO_ZONE | ALIGN | LIFT | LEAVE_ZONE | TO_OUTBOUND | DROP | RETURN | PAUSED_SAFETY
float32 progress                # 0~1
```

## 4. 토픽·이름 목록

| 이름 | 타입 | 보내는 쪽 → 받는 쪽 |
|---|---|---|
| `/conveyor/cmd_vel` | `std_msgs/Float64` | 분류 관리자 → Gazebo 컨베이어 (ros_gz_bridge) |
| `/conveyor/speed` | `std_msgs/Float64` | 컨베이어 실제 속도 → 비전·로봇팔 (예측 보정용) |
| `/conveyor_cam/image_raw` | `sensor_msgs/Image` | Gazebo → 비전 |
| `/vision/detections` | `BoxDetection` | 비전 → 분류 관리자 (추적 ID별로 색 확정 시 1회 + 위치 갱신) |
| `/vision/debug_image` | `sensor_msgs/Image` | 비전 → 업무 화면 |
| `/inventory` | `Inventory` | 분류 관리자 → 업무 화면·에이전트·관제 GUI |
| `/arm/pick_place` | `PickPlace` (액션) | 분류 관리자 → 로봇팔 |
| `/forklift/fetch_zone` | `FetchZone` (액션) | 업무 화면(에이전트) → 지게차 |
| `/forklift/camera/image_raw` | `sensor_msgs/Image` | Gazebo → 안전 모니터 |
| `/safety/alert` | `SafetyAlert` | 안전 모니터 → GUI 2개 |
| `/safety/pose_image` | `sensor_msgs/Image` | 안전 모니터 → 관제 GUI |
| `/forklift/spawn_pallet` | `SpawnPallet` (서비스) | 반출 미션 → 팔레트 스포너 (지게차 내부) |
| `/forklift/pallet/<이름>/attach`, `/detach` | `std_msgs/Empty` | 반출 미션·스포너 → Gazebo 포크–팔레트 붙이기 (`<이름>` = `pallet_<색>_<세대>`) |
| `/forklift/pallet/<이름>/state` | `std_msgs/String` | Gazebo → 지게차 (`attached` / `detached`, 바뀔 때만 발행) |
| `/world/factory/create` | `ros_gz_interfaces/SpawnEntity` (서비스) | 팔레트 스포너 → Gazebo (ros_gz_bridge) |
| `/e_stop` | `std_msgs/Bool` (TRANSIENT_LOCAL) | 관제 GUI → twist_mux 잠금·cmd_vel_gate·반출 미션·안전 모니터 (D-119) |
| `/safety/stop` | `std_msgs/Bool` (TRANSIENT_LOCAL) | 안전 모니터 → cmd_vel_gate(0 보냄)·반출 미션(일시 정지) |
| `/speed_limit` | `nav2_msgs/SpeedLimit` | 안전 모니터 → Nav2 controller (사람 4 m 안 30 %, 0 = 제한 없음) |
| `cmd_vel_drive` / `cmd_vel_mission` / `cmd_vel_mux` | `geometry_msgs/Twist` | Nav2(collision_monitor) / 반출 미션 → twist_mux → cmd_vel_gate (지게차 내부) |
| `/cmd_vel` | `geometry_msgs/Twist` | cmd_vel_gate → Gazebo (지게차는 이 노드만 보냄) |
| `/gripper/command` | `control_msgs/GripperCommand` (액션) | 로봇팔 노드 → 그리퍼 컨트롤러 |
| `/sorting/zone_poses` | 파라미터(YAML) | 색별 팔레트 위치·칸 12개 좌표 — 팔(플레이스)과 지게차(접근점)가 같은 파일 사용 |

## 5. 재고가 바뀌는 시점

| 사건 | 재고 변화 | 누가 반영 |
|---|---|---|
| `PickPlace` 성공 | 해당 색 +1 | 분류 관리자 |
| `FetchZone` 수락 | 해당 색 `reserved = true` (그 색은 팔이 놓지 않음) | 분류 관리자가 액션 상태 구독 |
| 인양(`LIFT`) 및 구역 이탈(`LEAVE_ZONE`) | 기존 적재 재고를 유지한다. 지게차는 구역을 벗어난 뒤 빈 교체 팔레트를 생성한다. | 지게차 / 분류 관리자 |
| 피드백 `DROP` 완료 | `outbound_free − 1` | 분류 관리자 |
| 하역·교체 팔레트 확인 | 출고장에서 기존 팔레트와 상자의 하역을 확인하고, 분류 구역에 교체 팔레트가 있으면 해당 색 재고를 0으로 갱신하고 예약을 해제한다. 일반 반출은 성공 결과 처리 시 확인한다. 1단 자동 반출은 분류 구역 재개 조건을 충족하면 `RETURN` 중에도 처리한다. | 분류 관리자 |
| `FetchZone` 실패·취소 | 인계 확인 전에는 재고와 예약을 유지하고 점검이 필요한 상태로 처리한다. | 분류 관리자 |

## 6. 지게차 확장 · 하중

> [D-129](../DECISION.md#d-129-지게차-확장-파트를-기능별로-나누고-마지막에-합친다) 하중 파트가 내보낼 토픽이다. [성민·가영 공동 합의안](FORKLIFT_EXPANSION_DESIGN.md#1주차-공동-합의안--합의-완료)은 확정됐으며, `LoadState.msg`와 하중 노드(`forklift_load`)의 `/forklift/load` 발행은 12/28에 추가했다. `pallet_weights` 연결과 `/forklift/limit/load` 발행도 반영했다.

### 6.1 메시지

```
# LoadState.msg — 하중 노드 → 속도 제한, 웹 관제
std_msgs/Header header          # stamp = 이 판단을 낸 시각 (기록·로그 대조용, 만료 판단에는 안 씀 → 6.4)
uint8 STATE_EMPTY=0             # 빈차: 포크에 붙은 팔레트 없음
uint8 STATE_LOADED=1            # 적재: 팔레트가 붙었고 하중을 앎
uint8 STATE_UNKNOWN=2           # 측정 불가: 붙었는데 하중을 모름, 또는 입력이 없음
uint8 state
string pallet                   # 붙은 팔레트 이름 (pallet_<색>_<세대>), 빈차면 ""
float32 load_kg                 # [kg] 팔레트 질량 + 상자 질량 합. 빈차 0, 측정 불가 -1
string reason                   # 측정 불가 사유 (화면 표시용), 그 외 ""
```

- 값이 유효한지는 `state != STATE_UNKNOWN`으로 본다. 유효 여부를 담는 필드는 따로 두지 않는다.
- `distance`(`SafetyAlert`)와 같은 규칙으로, 모르는 값은 `-1`이다.

### 6.2 토픽

| 이름 | 타입 | 보내는 쪽 → 받는 쪽 | 발행 |
|---|---|---|---|
| `/forklift/load` | `LoadState` | 하중 노드 → 웹 관제·로그 | 2 Hz + 상태가 바뀔 때 즉시 |
| `/forklift/limit/load` | `nav2_msgs/SpeedLimit` | 하중 노드 → 속도 제한 합치기(성민) | 2 Hz + 상태가 바뀔 때 즉시 |
| `/forklift/limit/person` | `nav2_msgs/SpeedLimit` | `safety_monitor` → 속도 제한 합치기(성민) | 2 Hz + 유효 판단이 바뀔 때 즉시 |

세 입력 토픽의 QoS는 `RELIABLE`, `VOLATILE`, 큐 깊이 1이다. 통합 구성에서 `cmd_vel_gate`가 두 제한을 합쳐 `/speed_limit`에 발행한다.

- 2 Hz로 계속 보내므로 늦게 켠 쪽도 0.5초 안에 받는다. 받는 쪽도 `RELIABLE`로 구독한다(BEST_EFFORT 발행은 하지 않음).
- 혼자 시험할 때는 `/forklift/limit/load`를 `/speed_limit`으로 remap해서 Nav2에 직접 연결한다(D-129): `ros2 run forklift_load load_node --ros-args -r /forklift/limit/load:=/speed_limit`. 합치기 구성(`merge_speed_limits:=true`)에서는 `sim_nav.launch.py`가 하중 노드를 함께 켜므로 따로 켜지 않는다(끄려면 `load:=false`).
- 속도 제한 타입은 기존 `/speed_limit`과 같은 `SpeedLimit`이다. Nav2 규칙대로 `percentage = true`이고, `speed_limit = 0`은 **제한 없음**이다.
- 퍼센트의 기준은 Nav2 최고 속도 `desired_linear_vel` = 1.0 m/s다(`nav2_params.yaml`). 예를 들어 60 %는 0.6 m/s다.
- 하중 제한과 사람 감지 제한은 둘 다 퍼센트로 보낸다. m/s는 쓰지 않는다.

**제한 합치기 규칙** (성민 `cmd_vel_gate`)

| 들어온 값 | 적용 |
|---|---|
| 하중 60 %, 사람 감지 0 (제한 없음) | 60 % |
| 하중 60 %, 사람 감지 30 % | 30 % |
| 둘 다 0 | 0 (제한 없음) |
| 하중 제한 만료 (6.4) | 하중 쪽을 `측정 불가` 제한(40 %)으로 보고 비교 |
| 사람 감지 첫 유효 판단 전 또는 1초 초과 미수신 | 통합 Gazebo에서 최종 주행 명령 0 |
| 사람 감지 정지 요청 | 제한값과 상관없이 기존 `/safety/stop` → `cmd_vel_gate`가 0을 보냄 |

- 규칙: 0인 값은 빼고, 나머지 중 가장 낮은 값을 쓴다. 남은 값이 없으면 0이다.
- 하중 노드는 정지를 요청하지 않는다. 제한만 보낸다.

### 6.3 상태 판단

| 상태 | 조건 | `load_kg` |
|---|---|---|
| 빈차 | `/forklift/pallet/*/state`에 `attached`인 팔레트가 없음 | 0 |
| 적재 | `attached`인 팔레트가 하나 있고, 들기 직전 `pallet_weights`의 `total_kg`와 팔레트 질량(SDF)을 모두 앎 | 팔레트 질량 + `total_kg` |
| 측정 불가 | `attached`인데 `total_kg`가 `null`, `pallet_weights`에 `model`이 그 팔레트인 색이 없음(`pallet_weights` 자체가 없는 `forklift_only` 포함), 팔레트 질량을 모름, 실은 팔레트가 둘 이상(아래), 시작 후 붙음 상태를 아직 모름 | -1 |

- **들기 직전 값 저장**: 팔레트가 `attached`로 바뀌는 순간, `pallet_weights`에서 `model`이 **그 팔레트 이름과 같은** 항목의 `total_kg`를 저장하고 운반 내내 쓴다. 색으로 찾지 않는다.
  - 이유: 운반 중(`LEAVE_ZONE` 뒤)에는 그 색의 `model`이 새 빈 팔레트로 바뀌는데, `total_kg`는 하역이 확인될 때(`RETURN` 중 또는 반출 종료)까지 이전 값으로 남는다(`clear_dispatched_inventory`). 운반 중에 다시 읽으면 빈 팔레트에 이전 무게가 붙는다.
- **`pallet_weights` 입력 만료**: 붙는 순간에 마지막 `pallet_weights`를 받은 지 **3초**가 넘었으면 쓰지 않고 `측정 불가`로 둔다. 실제 수신 간격이 약 1.1초(12/23 기록 최대 1.14초)라 6.4의 1초는 쓸 수 없다. 저장한 뒤에는 `pallet_weights`가 끊겨도 하역까지 저장값을 쓴다.
- **새 팔레트의 자동 부착은 무시**: `LEAVE_ZONE`에서 스포너가 빈 팔레트를 만들면 그 팔레트가 지게차에 잠깐 붙었다가 떼어진다(D-107 규칙 2, 스포너 `detach_timeout` 2초). 이미 실은 팔레트가 있을 때 새로 붙은 팔레트는 **3초 동안** 무시하고 상태를 유지한다. 3초가 지나도 붙어 있으면 스포너가 떼기에 실패한 것이므로 `측정 불가`로 바꾼다(`reason`: "팔레트 2개 부착").
- **시작할 때**: 붙음 상태는 바뀔 때만 발행되고 저장되지 않는다(TRANSIENT_LOCAL 아님). 시뮬레이션과 같은 launch로 켜면 시작 정리 중 자동 부착과 분리 신호를 받아 빈차가 된다. 부착을 확인하기 전에 분리 신호만 받은 경우에는 다른 팔레트가 실려 있을 수 있으므로 빈차로 확정하지 않는다. 부착 신호를 놓쳤거나 실행 중에 하중 노드만 다시 켜면 Gazebo 실제 위치로 포크 위 팔레트를 찾아 복원한다(스포너와 같은 기준). 포크 위에 없으면 빈차, 있으면 들기 직전 무게를 알 수 없으므로 하역할 때까지 `측정 불가`다. Gazebo 위치도 못 받으면 `측정 불가`로 둔다(`reason`: "붙음 상태 대기").
- 붙음 상태는 바뀔 때만 발행되므로, 시간이 지났다고 값을 만료시키지 않는다.

### 6.4 만료 (받는 쪽 규칙)

- 받는 쪽은 **마지막으로 받은 시각**(받는 쪽 컴퓨터 시계)을 기준으로, **1초**(발행 주기의 2배) 넘게 새 메시지가 없으면 `측정 불가`로 처리한다.
- `header.stamp`로 판단하지 않는 이유: 보내는 쪽과 받는 쪽의 `use_sim_time`이 다르면 두 시각을 비교할 수 없다. 팔레트 스포너도 같은 이유로 sim time을 쓰지 않는다.
- 노드가 시작한 뒤 첫 메시지를 받기 전에도 `측정 불가`로 처리한다.
- 만료 뒤 새 메시지가 오면 바로 그 값을 쓴다. 따로 기다리는 시간은 없다.
- 두 토픽은 같은 노드가 같은 타이머로 보내므로 함께 끊긴다. 속도 쪽은 `/forklift/limit/load`만, 웹 관제는 `/forklift/load`만 보고 판단한다.
- 웹 관제는 만료되면 "하중 수신 끊김"을 표시한다. `reason`으로 오는 측정 불가와 구분하기 위해서다.

### 6.5 상태별 속도 제한 (Gazebo 초기 시험값)

| 상태 | `/forklift/limit/load` | Nav2 구간 최고 속도 | 이유 |
|---|---|---|---|
| 빈차 | 0 (제한 없음) | 1.0 m/s | |
| 적재 | 60 % | 0.6 m/s | 운반 중 상자 미끄러짐 방지 |
| 측정 불가 | 40 % | 0.4 m/s | 무게를 모르면 가장 무거운 경우로 본다 |

- **반출 직진 구간**(`fetch_zone_server`의 `drive_line`)은 `/speed_limit`을 받지 않고 자기 속도로 움직인다.
  - 접근 0.25 m/s, 포크 넣기 0.10 m/s, 후진 0.30 m/s로, 모두 위 제한(0.4 m/s)보다 이미 느리다.
  - 통합 구성에서는 `cmd_vel_gate`가 합친 제한을 최종 속도 명령에도 적용한다. 선속도 상한은 `퍼센트 × 1.0 m/s ÷ 100`이며 반출 직진·후진도 포함한다.
  - 부호는 유지하고 크기로 비교한다(후진은 음수). 각속도가 함께 있으면 같은 비율로 줄여 주행 곡률을 유지한다.
  - 지금 값으로는 가장 낮은 제한(사람 감지 30 % = 0.3 m/s)도 직진 속도 이상이라 실제로 잘리는 구간은 없다. 직진 속도나 제한값을 바꿀 때를 위한 상한이다.

- 하중(kg)에 따라 단계를 나눌지는 1/4 시험에서 상자 미끄러짐을 잰 뒤 정한다.

### 6.6 확인 항목 결과 (12/23 합의 완료)

전체 합의 내용은 [설계 문서 공동 합의안](FORKLIFT_EXPANSION_DESIGN.md#1주차-공동-합의안--합의-완료)에 있다.

| 항목 | 결정 | 담당 |
|---|---|---|
| 토픽 이름·메시지 | `/forklift/load`(`LoadState`), `/forklift/limit/load`, `/forklift/limit/person`(`SpeedLimit`, 퍼센트) (6.2) | 함께 |
| `SpeedLimit = 0`의 뜻 | Nav2와 같이 **제한 없음**. 정지는 제한 토픽이 아니라 `/safety/stop`으로만 | 함께 |
| 만료 | 받는 쪽 수신 시각 기준 1초. 하중 만료 = `측정 불가` 제한(40 %), 사람 감지 만료 = 정지 (6.2 표·6.4) | 함께 |
| 상태별 제한값 | 빈차 0, 적재 60 %, 측정 불가 40 % (6.5) | 함께 |
| 제한 합치기 위치 | `cmd_vel_gate`(6.2 표) | 성민 |
| 반출 직진 구간에도 제한 적용 | 적용함. `cmd_vel_gate`가 최종 명령의 선속도를 자르고, Nav2에는 합친 값을 `/speed_limit`으로 보냄 (6.5) | 성민 |
| 5장 표 고치기 | 코드에 맞춰 고침. 재고는 하역·교체 팔레트 확인 뒤(`clear_dispatched_inventory`) 0이 된다 (5장) | 성민 (`sorting_vision` 주인) |
