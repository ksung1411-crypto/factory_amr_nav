"""반출 미션 서버 (FetchZone): 색 구역의 팔레트를 들어 출고장 빈 칸에 내려놓고 대기점으로 돌아온다.

  액션  /forklift/fetch_zone (factory_interfaces/FetchZone)   ← 업무 화면·에이전트·관제 GUI가 부름
  직접 불러 보기
    ros2 action send_goal /forklift/fetch_zone factory_interfaces/action/FetchZone "{color: RED}" --feedback

단계 (피드백 stage)
  TO_ZONE      Nav2로 구역 진입 직전 위치(zone_poses.yaml pre_dock)까지
  ALIGN        팔레트 중심선에 맞춰 곧게 다가가 포크를 포켓에 넣음 (옆·방향을 계속 바로잡으며 직진)
  LIFT         팔레트 붙이기(DetachableJoint attach) → 포크 0.06 m (붙인 자리에서 고정되므로 팔레트도 6 cm 뜸, D-107 규칙 1)
  LEAVE_ZONE   곧게 후진해 진입 직전 위치로 → 1초 정지 → 빈 팔레트 스폰(/forklift/spawn_pallet, D-107 규칙 3)
  TO_OUTBOUND  Nav2로 출고장 빈 칸 앞(pre_drop_x)까지
  DROP         곧게 들어가 칸 중심에 팔레트를 맞춤 → 포크 내림 → 떼기(detach)
  RETURN       곧게 후진 → Nav2로 대기점
  PAUSED_SAFETY  /safety/stop(사람 가까움) 또는 /e_stop(비상정지)이면 그 자리에서 멈추고 기다림.
               Nav2 구간은 목표를 취소했다가 해제되면 같은 목표를 다시 보냄. 멈춘 시간은 시간 초과에서 뺌 (D-119)

단순화 (DECISION D-116)
  ALIGN·DROP의 직진 정렬은 Gazebo 실제 위치(팔레트·지게차)를 쓴다. 포크와 팔레트 포켓 사이 여유가 옆으로 ±25 mm인데
  AMCL 위치 추정 오차는 평균 약 11 cm라 그대로는 포크가 포켓에 못 들어간다. 실제 지게차는 포켓을 찾는 센서로 맞춘다.
  Nav2 이동(TO_ZONE·TO_OUTBOUND·RETURN)은 AMCL 위치로 한다.

Gazebo 위치와 시각은 gz.transport로 직접 받는다. 직진·회전 제한은
Gazebo 시각, 위치 수신 및 미션 통신 감시는 실제 시각을 쓴다.
"""
import math
import os
import threading
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from factory_interfaces.action import FetchZone
from factory_interfaces.msg import Inventory
from factory_interfaces.srv import SpawnPallet
from geometry_msgs.msg import PoseStamped, Twist
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from gz.transport13 import SubscribeOptions
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, Float64, String

STAGES = ['TO_ZONE', 'ALIGN', 'LIFT', 'LEAVE_ZONE', 'TO_OUTBOUND', 'DROP', 'RETURN']
COLORS = ['BLUE', 'RED', 'GREEN', 'YELLOW']      # Inventory.counts 순서
FORK_CENTER_X = 0.80        # base_link에서 포크 날 가운데까지 (포크 x +0.5 ~ +1.1) = 팔레트 중심이 올 자리
PALLET_HALF_LEN = 0.30      # 진입 방향 팔레트 반 길이
FORK_TIP_X = 1.10
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class Aborted(Exception):
    """미션을 멈춰야 할 때 (실패·취소). 메시지는 화면 표시용 한국어."""


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class NavTurnBudget:
    """Count actual rotation while the forklift remains in one small area."""

    def __init__(self, pose):
        self.anchor = pose[:2]
        self.yaw = pose[2]
        self.travel = 0.0

    def exceeded(self, pose):
        if math.hypot(pose[0] - self.anchor[0], pose[1] - self.anchor[1]) > 0.20:
            self.anchor = pose[:2]
            self.travel = 0.0
        else:
            # Sum both directions, including paths that oscillate or cross ±π.
            self.travel += abs(wrap(pose[2] - self.yaw))
        self.yaw = pose[2]
        return self.travel >= math.radians(150)


class FetchZoneServer(Node):
    def __init__(self):
        super().__init__('fetch_zone_server')
        gz_share = get_package_share_directory('factory_gazebo')
        self.declare_parameter('zone_poses_file', os.path.join(gz_share, 'config', 'zone_poses.yaml'))
        self.declare_parameter('world_name', 'factory')
        self.declare_parameter('robot_name', 'forklift')
        # 직진 속도 (2026-12-02 단축: 0.12 / 0.06 / 0.15 → 0.25 / 0.10 / 0.30, 반출 1회 약 134초가 너무 길어서)
        self.declare_parameter('approach_speed', 0.25)    # [m/s] 팔레트로 직진할 때
        self.declare_parameter('insert_speed', 0.10)      # [m/s] 포크를 포켓에 넣을 때 (옆 여유 ±25 mm라 조심)
        self.declare_parameter('reverse_speed', 0.30)     # [m/s] 후진
        # [m] 팔레트를 들 때 포크 높이. 붙이기(attach)가 그 자리에서 고정하므로 팔레트도 포크만큼 뜬다
        # (0.12로 했더니 팔레트가 11 cm 뜸, 2026-12-02) → 6 cm면 바닥에서 충분히 떨어지고 덜 흔들림
        self.declare_parameter('lift_up', 0.06)
        self.declare_parameter('staging_gap', 0.5)        # [m] 포크 끝이 팔레트 앞면에서 이만큼 떨어진 곳에서 정렬 확인
        self.declare_parameter('align_tolerance', 0.015)  # [m] 포크를 넣기 전 옆 어긋남 허용
        self.declare_parameter('nav_timeout', 240.0)      # [s] Nav2 한 구간
        p = lambda n: self.get_parameter(n).value          # noqa: E731
        self.p = p
        with open(p('zone_poses_file')) as f:
            self.zone = yaml.safe_load(f)
        self.robot = p('robot_name')
        gens = self.zone.get('max_generations', 2)
        fmt = self.zone.get('pallet_name_format', 'pallet_{color}_{gen}')
        self.pallet_names = [fmt.format(color=c.lower(), gen=g) for c in COLORS for g in range(gens)]

        cb = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.poses = {}               # Gazebo 실제 위치: 이름 → (x, y, yaw)
        self.poses_time = 0.0
        self.robot_sim_time = None
        self.robot_progress_time = 0.0
        self.lift_pos = None
        self.lift_sample_time = 0.0
        self.pallet_state = {}        # 이름 → "attached" / "detached"
        self.inventory = None
        self.busy = False
        watch_gate = self.declare_parameter('watch_speed_gate', False).value
        self.halt = {'safety': False, 'e_stop': False, 'gate': watch_gate}
        self.stage = None

        # 직진 동작 속도 명령 → twist_mux(우선순위 20) → cmd_vel_gate → Gazebo (D-119)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel_mission', 10)
        self.lift_pub = self.create_publisher(Float64, '/forklift/lift_cmd', 10)
        self.attach_pub = {n: self.create_publisher(Empty, f'/forklift/pallet/{n}/attach', 10) for n in self.pallet_names}
        self.detach_pub = {n: self.create_publisher(Empty, f'/forklift/pallet/{n}/detach', 10) for n in self.pallet_names}
        for n in self.pallet_names:
            self.create_subscription(String, f'/forklift/pallet/{n}/state',
                                     lambda m, n=n: self._set_state(n, m.data), 10, callback_group=cb)
        self.create_subscription(JointState, 'joint_states', self._on_joints, 10, callback_group=cb)
        self.create_subscription(Inventory, '/inventory', lambda m: setattr(self, 'inventory', m), 10, callback_group=cb)
        self.create_subscription(Bool, '/safety/stop', lambda m: self.halt.__setitem__('safety', m.data), LATCHED,
                                 callback_group=cb)
        self.create_subscription(Bool, '/e_stop', lambda m: self.halt.__setitem__('e_stop', m.data), LATCHED,
                                 callback_group=cb)
        if watch_gate:
            # Pause the mission while the gate is waiting for a fresh person decision.
            self.create_subscription(Bool, '/cmd_vel_gate/blocked',
                                     lambda m: self.halt.__setitem__('gate', m.data), LATCHED,
                                     callback_group=cb)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=cb)
        self.path_follower = ActionClient(self, FollowPath, 'follow_path', callback_group=cb)
        self.planner = ActionClient(self, ComputePathToPose, 'compute_path_to_pose', callback_group=cb)
        self.nav_tree = os.path.join(get_package_share_directory('forklift_mission'), 'config',
                                     'short_route.xml')
        self.spawn_cli = self.create_client(SpawnPallet, '/forklift/spawn_pallet', callback_group=cb)

        self.gz = GzNode()
        opts = SubscribeOptions()
        opts.msgs_per_sec = 20
        if not self.gz.subscribe(Pose_V, f"/world/{p('world_name')}/dynamic_pose/info", self._on_poses, opts):
            self.get_logger().error('Gazebo 위치 토픽 구독 실패')

        self.server = ActionServer(self, FetchZone, '/forklift/fetch_zone', execute_callback=self.execute,
                                   goal_callback=self.on_goal, cancel_callback=lambda _g: CancelResponse.ACCEPT,
                                   callback_group=cb)
        self.get_logger().info('반출 미션 서버 시작: /forklift/fetch_zone')

    # ------------------------------------------------------------------ 받기
    def _set_state(self, name, data):
        with self.lock:
            self.pallet_state[name] = data

    def _on_joints(self, msg):
        if 'lift_joint' in msg.name:
            with self.lock:
                self.lift_pos = msg.position[msg.name.index('lift_joint')]
                self.lift_sample_time = time.monotonic()

    def _on_poses(self, msg):
        poses = {}
        for pose in msg.pose:
            if pose.name == self.robot or pose.name.startswith('pallet_'):
                q = pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                poses[pose.name] = (pose.position.x, pose.position.y, yaw)
        if poses:
            with self.lock:
                self.poses.update(poses)
                self.poses_time = time.monotonic()
                if self.robot in poses:
                    stamp = msg.header.stamp
                    sim_time = stamp.sec + stamp.nsec * 1e-9
                    if sim_time != self.robot_sim_time:
                        self.robot_progress_time = self.poses_time
                    self.robot_sim_time = sim_time

    def motion_time(self):
        # Use the robot pose stamp so slow Gazebo rendering does not consume
        # the movement budget. A stalled simulator still aborts in wall time.
        with self.lock:
            if (self.robot_sim_time is None
                    or time.monotonic() - self.robot_progress_time > 2.0):
                raise Aborted('Gazebo 지게차 위치 시각이 2초 넘게 진행되지 않음')
            return self.robot_sim_time

    def motion_elapsed(self, start):
        elapsed = self.motion_time() - start
        if elapsed < 0:
            raise Aborted('이동 중 Gazebo 시각이 초기화됨')
        return elapsed

    def pose(self, name):
        with self.lock:
            if time.monotonic() - self.poses_time > 2.0:
                raise Aborted('Gazebo 위치를 2초 넘게 못 받음')
            if name not in self.poses:
                raise Aborted(f'{name} 위치를 모름')
            return self.poses[name]

    # ------------------------------------------------------------------ 목표 받기
    def on_goal(self, goal):
        if goal.color not in COLORS:
            self.get_logger().warn(f'거절: 모르는 색 {goal.color!r}')
            return GoalResponse.REJECT
        if self.busy:
            self.get_logger().warn('거절: 다른 반출 미션 진행 중')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    # ------------------------------------------------------------------ 미션
    def execute(self, gh):
        self.busy = True
        color = gh.request.color
        result = FetchZone.Result()
        self.gh = gh
        self.stage = None
        t0 = time.monotonic()
        # The sorting zone can start filling its replacement pallet while
        # this forklift is returning. Count the cargo before moving it.
        cargo_count = self._count(color)
        try:
            self.run(color, gh)
            result.success = True
            result.delivered_count = cargo_count
            gh.succeed()
            self.get_logger().info(f'{color} 반출 완료 ({time.monotonic() - t0:.0f}초)')
        except Aborted as e:
            self.stop()
            result.success = False
            result.error = str(e)
            self.get_logger().error(f'{color} 반출 중단: {e}')
            if gh.is_cancel_requested:
                gh.canceled()
            else:
                gh.abort()
        finally:
            self.busy = False
        return result

    def run(self, color, gh):
        z = self.zone['pallets'][color]
        pre = z['pre_dock']
        pallet = self.pallet_in_zone(color)
        self.free_outbound_slots()
        self.get_logger().info(f'{color} 반출 시작: {pallet}')
        heading = pre['yaw']

        # 1) 구역 진입 직전까지
        self.feedback('TO_ZONE')
        self.set_lift(0.0, wait=False)
        self.navigate_to_pickup(color, z)

        # 2) 정렬 → 포크 넣기 (팔레트 실제 위치 기준)
        self.feedback('ALIGN')
        self.set_lift(0.0)
        px, py, _ = self.pose(pallet)
        hx, hy = math.cos(heading), math.sin(heading)
        # Nav2 도착 오차(옆으로 10 ~ 20 cm)는 직진하며 바로잡기엔 거리가 짧을 수 있음 (빨강·초록은 5 cm뿐)
        # → 진입 직전 위치(회전 여유가 있게 정한 곳)에서 비스듬히 후진해 중심선에 올라탄 뒤 들어감
        self.correct_lateral(px, py, heading)
        stage_d = FORK_CENTER_X + PALLET_HALF_LEN + (FORK_TIP_X - FORK_CENTER_X) + self.p('staging_gap')
        self.drive_line(px - stage_d * hx, py - stage_d * hy, heading, self.p('approach_speed'), '정렬 지점')
        lat = self.lateral_error(px, py, heading)
        if abs(lat) > self.p('align_tolerance'):
            raise Aborted(f'포크를 넣기 전 옆 어긋남 {lat * 100:.1f} cm (허용 {self.p("align_tolerance") * 100:.1f} cm)')
        self.drive_line(px - FORK_CENTER_X * hx, py - FORK_CENTER_X * hy, heading, self.p('insert_speed'), '포크 넣기')

        # 3) 붙이고 들기
        self.feedback('LIFT')
        self.attach(pallet)
        self.set_lift(self.p('lift_up'))

        # 4) 구역 벗어나기 → 멈춤 → 빈 팔레트 스폰
        self.feedback('LEAVE_ZONE')
        self.drive_line(pre['x'], pre['y'], heading, self.p('reverse_speed'), '후진')
        self.stop()
        time.sleep(1.0)      # 스포너는 최근 1초 위치 변화로 '멈춤'을 판단함
        self.spawn_empty(color)

        # 5) 출고장 칸 앞까지 (출고장은 −x 방향으로 들어감)
        self.feedback('TO_OUTBOUND')
        ob = self.zone['outbound']
        drop_heading = ob['pre_drop_yaw']
        # Keep the existing clear approach corridor. Pick the reachable free
        # slot with the shortest costmap-checked route from the loaded forklift.
        slot_i, slot, approach = self.nearest_outbound_slot(drop_heading, color)
        entry = slot.get('approach_entry')
        if entry is not None:
            # Enter from the east so the westward staging goal stays ahead.
            self.nav_to(entry['x'], entry['y'], entry['yaw'],
                        f'출고장 O{slot_i + 1} 동쪽 진입', waypoint_handoff_deg=25.0,
                        waypoint_handoff_distance=0.30)
        approach_via = slot.get('approach_via')
        if approach_via is not None:
            # Align the loaded forks before entering the shorter unloading lane.
            self.nav_to(approach_via['x'], approach_via['y'], drop_heading,
                        f'출고장 O{slot_i + 1} 접근 방향 정렬',
                        waypoint_handoff_deg=25.0, waypoint_handoff_distance=0.35)
        self.nav_to(approach.pose.position.x, approach.pose.position.y,
                    drop_heading, f'출고장 O{slot_i + 1} 정렬 전', outbound_handoff=True,
                    straight_start=(approach_via['x'], approach.pose.position.y)
                    if approach_via is not None else None)

        # 6) 들어가서 내려놓기
        self.feedback('DROP')
        self.place_outbound(pallet, slot, drop_heading)

        # 7) 빠져나와 대기점으로
        self.feedback('RETURN')
        # Back out along the unloading lane to the selected staging point.
        # At pre_drop_x the forklift is still close to the delivered pallet
        # when Nav2 starts to turn the forks toward standby.
        # Turn toward the return aisle from its own staging line.
        self.drive_line(slot.get('return_backout_x', approach.pose.position.x), approach.pose.position.y,
                        drop_heading, self.p('reverse_speed'), '출고장 정렬 지점까지 후진')
        self.return_to_standby(slot)
        self.feedback('RETURN', done=True)

    def navigate_to_pickup(self, color, zone):
        vias = zone.get('pickup_via', [])
        if isinstance(vias, dict):
            vias = [vias]
        previous = None
        for via in vias:
            # Each waypoint hands off to another collision-checked Nav2 leg.
            straight_start = None
            if via.get('straight_from_standby'):
                standby = self.zone['standby']
                rx, ry, ryaw = self.pose(self.robot)
                # A fetch requested away from standby should use ordinary Nav2 planning.
                if (math.hypot(rx - standby['x'], ry - standby['y']) < 0.30
                        and abs(wrap(ryaw - standby['yaw'])) < math.radians(15)):
                    straight_start = (standby['x'], standby['y'])
            elif via.get('straight_from_previous') and previous is not None:
                straight_start = (previous['x'], previous['y'])
            self.nav_to(via['x'], via['y'], via['yaw'], f'{color} 통로 진입',
                        waypoint_handoff_deg=via.get('handoff_deg', 12.0),
                        waypoint_handoff_distance=via.get('handoff_distance', 0.20),
                        straight_start=straight_start)
            previous = via
        pre = zone['pre_dock']
        self.nav_to(pre['x'], pre['y'], pre['yaw'], f'{color} 진입 직전',
                    pickup_handoff=color == 'BLUE')

    def return_to_standby(self, slot):
        via = slot.get('return_via')
        if via is not None:
            # Clear the outbound aisle before turning toward the standby approach.
            self.nav_to(via['x'], via['y'], via['yaw'], '출고장 복귀 경유점',
                        waypoint_handoff_deg=20.0)
        sb = self.zone['standby']
        reverse_start = slot.get('standby_reverse_start')
        if reverse_start is not None:
            x, y = reverse_start['x'], reverse_start['y']
            heading = sb['yaw']
            radius = x - via['x']
            arc_y = y + radius
            # Follow a forward curve onto the parking line with no in-place turn.
            # The forks already face east when the forklift reverses west.
            poses = [self.nav_pose(via['x'], via['y'], -math.pi / 2),
                     self.nav_pose(via['x'], arc_y, -math.pi / 2)]
            for step in range(1, 26):
                angle = math.pi * step / 50
                poses.append(self.nav_pose(x - radius * math.cos(angle),
                                           arc_y - radius * math.sin(angle), angle - math.pi / 2))
            self.nav_to(x, y, heading, '대기점 후진선 전진 진입', fixed_poses=poses,
                        waypoint_handoff_deg=8.0, waypoint_handoff_distance=0.12)
            self.drive_line(sb['x'], sb['y'], heading, self.p('reverse_speed'), '대기점 후진')
            rx, ry, ryaw = self.pose(self.robot)
            error = math.hypot(rx - sb['x'], ry - sb['y'])
            if error > 0.15 or abs(wrap(ryaw - sb['yaw'])) > math.radians(8):
                raise Aborted(f'대기점 후진 정렬 오차 {error:.2f} m')
            self.get_logger().info(f'대기점 후진 복귀 완료: 중심 오차 {error * 100:.1f} cm')
            return
        entry = self.zone.get('standby_approach')
        if entry is not None:
            # Enter the standby lane from the northwest so the final
            # correction to the parked heading stays within the turn budget.
            self.nav_to(entry['x'], entry['y'], entry['yaw'], '대기점 진입')
        self.nav_to(sb['x'], sb['y'], sb['yaw'], '대기점')

    def place_outbound(self, pallet, slot, nominal_heading):
        rx, ry, ryaw = self.pose(self.robot)
        px, py, pyaw = self.pose(pallet)
        # The attachment preserves the actual pallet offset and yaw on the
        # forks. Aim the carried pallet at the slot, using its 180° symmetry.
        nominal_error = 0.5 * wrap(2.0 * (pyaw + wrap(nominal_heading - ryaw) - slot['yaw']))
        heading = wrap(nominal_heading - nominal_error)
        if abs(wrap(heading - ryaw)) > math.radians(70):
            raise Aborted('출고장 접근 방향 오차가 커서 하역 정지')
        self.rotate_to(heading)
        delta = wrap(heading - ryaw)
        tx = slot['x'] - ((px - rx) * math.cos(delta) - (py - ry) * math.sin(delta))
        ty = slot['y'] - ((px - rx) * math.sin(delta) + (py - ry) * math.cos(delta))
        self.correct_lateral(tx, ty, heading)
        self.rotate_to(heading)
        self.drive_line(tx, ty, heading, self.p('insert_speed'), '출고장 팔레트 정렬')
        px, py, pyaw = self.pose(pallet)
        error = math.hypot(px - slot['x'], py - slot['y'])
        yaw_error = abs(0.5 * wrap(2.0 * (pyaw - slot['yaw'])))
        self.get_logger().info(
            f'{pallet} 하역 직전 오차: 중심 {error * 100:.1f} cm, 방향 {math.degrees(yaw_error):.1f}°')
        if error > 0.04 or yaw_error > math.radians(4):
            raise Aborted('출고장 팔레트 위치 또는 방향 오차가 커서 하역 정지')
        self.set_lift(0.0)
        self.detach(pallet)

    # ------------------------------------------------------------------ 판단
    def pallet_in_zone(self, color):
        c = self.zone['pallets'][color]['center']
        best = None
        for name in self.pallet_names:
            if not name.startswith(f'pallet_{color.lower()}_'):
                continue
            with self.lock:
                if name not in self.poses:
                    continue
                x, y, _ = self.poses[name]
            d = math.hypot(x - c['x'], y - c['y'])
            if d < 0.15 and (best is None or d < best[1]):
                best = (name, d)
        if best is None:
            raise Aborted(f'{color} 구역에 팔레트가 없음')
        return best[0]

    def free_outbound_slots(self):
        with self.lock:
            occupied = [(x, y) for name, (x, y, _) in self.poses.items() if name.startswith('pallet_')]
        free = [(i, slot) for i, slot in enumerate(self.zone['outbound']['slots'])
                if all(math.hypot(x - slot['x'], y - slot['y']) >= 0.35 for x, y in occupied)]
        if not free:
            raise Aborted('출고장 빈 칸이 없음')
        return free

    def outbound_approach_slot(self, index, slot, color):
        if color == 'RED' and index in (1, 2, 3) and (index == 1 or 'approach_via' not in slot):
            # For O2, RED keeps its northbound entry instead of the shared southbound approach.
            # RED exits facing east. Start with a northbound leg for O2 or a
            # southbound leg for O3/O4 before lining up with the westbound lane.
            entry_y = slot['y'] + 1.2 if index == 1 else -0.85
            entry_yaw = math.pi / 2 if index == 1 else -math.pi / 2
            # Back out into the same open aisle used for O1 before parking.
            west_aisle = self.zone['outbound']['slots'][0]
            return_route = {key: west_aisle[key]
                            for key in ('return_backout_x', 'return_via', 'standby_reverse_start')
                            if key in west_aisle}
            return {**return_route, **slot,
                    'approach_entry': {'x': -2.6, 'y': entry_y, 'yaw': entry_yaw},
                    'approach_via': {'x': -3.65, 'y': slot['y']}}
        return slot

    def nearest_outbound_slot(self, heading, color):
        if not self.planner.wait_for_server(timeout_sec=5.0):
            raise Aborted('Nav2 경로 계산 서버가 없음')
        pre_x = self.zone['outbound']['pre_drop_x']
        candidates = []
        rejected = []
        for i, outbound_slot in self.free_outbound_slots():
            slot = self.outbound_approach_slot(i, outbound_slot, color)
            entry = slot.get('approach_entry')
            via = slot.get('approach_via')
            stages = []
            if entry is not None:
                stages.append(self.nav_pose(entry['x'], entry['y'], entry['yaw']))
            if via is not None:
                stages.append(self.nav_pose(via['x'], via['y'], heading))
            via_length = 0.0
            start = None
            for stage_index, stage in enumerate(stages, start=1):
                leg = self.plan_outbound_leg(stage, start)
                if not leg:
                    break
                via_length += self.outbound_path_length(leg)
                start = stage
            if stages and start is not stages[-1]:
                rejected.append(f'O{i + 1} 경유점 {stage_index}: 경로 없음')
                continue
            # Validate the unloading direction on the leg the forklift will drive.
            for offset in (1.2, 1.5, 1.8):
                approach = self.nav_pose(pre_x - offset * math.cos(heading),
                                         slot['y'] - offset * math.sin(heading), heading)
                points = self.plan_outbound_leg(approach, start)
                arrival_error = self.outbound_arrival_error(points, heading)
                if arrival_error <= math.radians(30):
                    length = via_length + self.outbound_path_length(points)
                    # Include the remaining straight drive after Nav2.
                    candidates.append((length + offset, length, i, arrival_error, slot, approach))
                else:
                    reason = (f'방향 오차 {math.degrees(arrival_error):.1f}°'
                              if math.isfinite(arrival_error) else '방향을 확인할 만큼 경로가 없음')
                    rejected.append(f'O{i + 1} 정렬 거리 {offset:.1f} m: {reason}')
        if not candidates:
            details = ', '.join(rejected)
            raise Aborted(f'하역 방향에 맞춰 진입할 수 있는 출고장 경로를 찾지 못함 ({details})')
        _, length, i, arrival_error, slot, approach = min(candidates, key=lambda item: item[:4])
        self.get_logger().info(f'출고장 O{i + 1}: 접근 경로 {length:.2f} m, '
                               f'마지막 구간 방향 오차 {math.degrees(arrival_error):.1f}°')
        return i, slot, approach

    def plan_outbound_leg(self, target, start=None):
        goal = ComputePathToPose.Goal(goal=target, planner_id='GridBased')
        if start is not None:
            goal.start = start
            goal.use_start = True
        pending = self.planner.send_goal_async(goal)
        deadline = time.monotonic() + 5.0
        while not pending.done() and time.monotonic() < deadline:
            self.check_cancel()
            time.sleep(0.05)
        if not pending.done() or not pending.result().accepted:
            return []
        handle = pending.result()
        result = handle.get_result_async()
        deadline = time.monotonic() + 5.0
        while not result.done() and time.monotonic() < deadline:
            self.check_cancel()
            time.sleep(0.05)
        if not result.done():
            handle.cancel_goal_async()
            return []
        response = result.result()
        if response.status != GoalStatus.STATUS_SUCCEEDED:
            return []
        return [pose.pose.position for pose in response.result.path.poses]

    @staticmethod
    def outbound_path_length(points):
        return sum(math.hypot(a.x - b.x, a.y - b.y) for a, b in zip(points, points[1:]))

    @staticmethod
    def outbound_arrival_error(points, heading):
        if len(points) < 2:
            return math.inf
        end = points[-1]
        # Check the end of the path over a useful baseline, not just one
        # grid cell whose tangent can be distorted by costmap discretization.
        for point in reversed(points[:-1]):
            dx, dy = end.x - point.x, end.y - point.y
            if math.hypot(dx, dy) >= 0.45:
                return abs(wrap(math.atan2(dy, dx) - heading))
        return math.inf

    def lateral_error(self, px, py, heading):
        """지게차 중심이 팔레트 중심선(진입 방향)에서 옆으로 벗어난 거리 [m] (+ = 왼쪽)."""
        rx, ry, _ = self.pose(self.robot)
        return -math.sin(heading) * (rx - px) + math.cos(heading) * (ry - py)

    def _count(self, color):
        inv = self.inventory
        return int(inv.counts[COLORS.index(color)]) if inv is not None else 0

    # ------------------------------------------------------------------ 움직이기
    def feedback(self, stage, done=False):
        fb = FetchZone.Feedback()
        fb.stage = stage
        base = self.stage if stage == 'PAUSED_SAFETY' else stage        # 멈춘 동안은 멈추기 전 단계의 진행률
        fb.progress = 1.0 if done else (STAGES.index(base) / len(STAGES) if base in STAGES else 0.0)
        self.gh.publish_feedback(fb)
        if stage != 'PAUSED_SAFETY':
            self.stage = stage
        if not done:
            self.get_logger().info(f'단계: {stage}')

    def halted(self):
        return any(self.halt.values())

    def wait_while_halted(self):
        """안전 정지·비상정지가 켜져 있으면 풀릴 때까지 기다린다. 기다린 시간[s]을 돌려줌 (시간 초과 계산에서 뺌).
        속도 0은 cmd_vel_gate가 보내므로 여기서는 미션 쪽 명령만 멈춘다."""
        if not self.halted():
            return 0.0
        t0 = time.monotonic()
        why = '사람 감지 제한 수신 대기'
        if self.halt['e_stop']:
            why = '비상정지'
        elif self.halt['safety']:
            why = '사람 가까움'
        self.get_logger().warn(f'{why} → 일시 정지 ({self.stage} 중)')
        resume = self.stage
        self.feedback('PAUSED_SAFETY')
        self.stop()
        while self.halted():
            self.check_cancel()
            time.sleep(0.1)
        waited = time.monotonic() - t0
        self.get_logger().info(f'해제 → {resume} 이어서 ({waited:.1f}초 멈춤)')
        if resume:
            self.feedback(resume)
        return waited

    def check_cancel(self):
        if self.gh.is_cancel_requested:
            raise Aborted('취소됨')

    def stop(self):
        for _ in range(3):
            self.cmd_pub.publish(Twist())
            time.sleep(0.03)

    def drive_line(self, tx, ty, heading, speed, what, timeout=None):
        """목표점(tx, ty)까지 heading 방향 직선을 따라 앞·뒤로 움직인다. 옆 어긋남·방향을 계속 바로잡는다.
        목표가 앞에 있으면 전진, 뒤에 있으면 후진 (지게차는 계속 heading을 바라봄)."""
        hx, hy = math.cos(heading), math.sin(heading)
        rx, ry, _ = self.pose(self.robot)
        dist0 = abs((tx - rx) * hx + (ty - ry) * hy)
        timeout = timeout or (dist0 / max(speed, 0.02) * 2.5 + 10.0)
        t0 = self.motion_time()
        while True:
            self.check_cancel()
            if self.halted():
                paused_at = self.motion_time()
                self.wait_while_halted()
                t0 += self.motion_elapsed(paused_at)
            rx, ry, ryaw = self.pose(self.robot)
            along = (tx - rx) * hx + (ty - ry) * hy               # + = 목표가 앞
            lat = -hy * (rx - tx) + hx * (ry - ty)                # + = 선 왼쪽에 있음
            dyaw = wrap(ryaw - heading)
            if abs(along) < 0.008:
                break
            if self.motion_elapsed(t0) > timeout:
                raise Aborted(f'{what}: Gazebo {timeout:.0f}초 안에 못 감 (남은 거리 {along:.2f} m)')
            v = math.copysign(min(speed, 0.6 * abs(along) + 0.015), along)
            # 옆으로 벗어나면 선 쪽으로 머리를 돌리고(뒤로 갈 땐 반대), 방향 오차를 줄임
            want = -math.copysign(1.0, v) * max(-0.35, min(0.35, 2.5 * lat))
            w = max(-0.5, min(0.5, -2.0 * (dyaw - want)))
            t = Twist()
            t.linear.x, t.angular.z = v, w
            self.cmd_pub.publish(t)
            time.sleep(0.05)
        self.stop()

    def rotate_to(self, yaw, timeout=20.0):
        """제자리에서 yaw 방향으로 돈다 (차동구동)."""
        t0 = self.motion_time()
        while True:
            self.check_cancel()
            if self.halted():
                paused_at = self.motion_time()
                self.wait_while_halted()
                t0 += self.motion_elapsed(paused_at)
            err = wrap(yaw - self.pose(self.robot)[2])
            if abs(err) < 0.01:
                break
            if self.motion_elapsed(t0) > timeout:
                raise Aborted(f'제자리 회전 {math.degrees(yaw):.0f}°를 Gazebo {timeout:.0f}초 안에 못 함')
            t = Twist()
            t.angular.z = max(-0.5, min(0.5, 1.5 * err + math.copysign(0.05, err)))
            self.cmd_pub.publish(t)
            time.sleep(0.05)
        self.stop()

    def correct_lateral(self, px, py, heading, tries=3):
        """팔레트 중심선에서 옆으로 벗어났으면 비스듬히(최대 약 30°) 후진해 선 위로 올라간 뒤 heading으로 돈다.
        후진이라 팔레트에서 멀어지는 쪽으로만 움직인다."""
        hx, hy = math.cos(heading), math.sin(heading)
        for _ in range(tries):
            lat = self.lateral_error(px, py, heading)
            if abs(lat) <= self.p('align_tolerance') * 0.7:
                break
            rx, ry, _ = self.pose(self.robot)
            back = max(0.30, 1.8 * abs(lat))                       # 비스듬한 정도: atan(lat / back) ≤ 약 30°
            along = (rx - px) * hx + (ry - py) * hy                # 팔레트 중심 기준 지금 위치(진입 방향 성분)
            tx, ty = px + (along - back) * hx, py + (along - back) * hy     # 선 위, 지금보다 back만큼 뒤
            face = math.atan2(ry - ty, rx - tx)                    # 목표점에서 지금 위치를 보는 방향 = 후진할 때 바라볼 방향
            self.get_logger().info(f'옆 어긋남 {lat * 100:.1f} cm → {math.degrees(wrap(face - heading)):+.0f}° 비스듬히 {math.hypot(rx - tx, ry - ty):.2f} m 후진')
            self.rotate_to(face)
            self.drive_line(tx, ty, face, self.p('reverse_speed'), '비스듬히 후진')
            self.rotate_to(heading)

    def set_lift(self, h, wait=True, timeout=10.0):
        self.lift_pub.publish(Float64(data=float(h)))
        if not wait:
            return
        start = self.motion_time()
        wall_deadline = time.monotonic() + 60.0
        command = h
        next_adjustment = 1.0
        while True:
            self.check_cancel()
            elapsed = self.motion_elapsed(start)
            with self.lock:
                actual = self.lift_pos
                sample_age = time.monotonic() - self.lift_sample_time
            if actual is not None and sample_age <= 1.0:
                tolerance = 0.01 if h > 0 else 0.02
                if abs(actual - h) < tolerance:
                    return
                if h > 0 and elapsed >= next_adjustment:
                    # Compensate measured position droop under load while
                    # retaining the physical lift target before driving.
                    command = min(h + 0.04, 0.15, max(h, command + (h - actual)))
                    next_adjustment = elapsed + 1.0
            if elapsed >= timeout or time.monotonic() >= wall_deadline:
                raise Aborted(f'포크 상승/하강 목표 {h:.3f} m, 실측 {actual} m, 최종 명령 {command:.3f} m')
            self.lift_pub.publish(Float64(data=float(command)))
            time.sleep(0.1)

    def _wait_state(self, name, want, pub, timeout=3.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            pub.publish(Empty())
            with self.lock:
                if self.pallet_state.get(name) == want:
                    return
            time.sleep(0.2)
        raise Aborted(f'{name} {"붙이기" if want == "attached" else "떼기"} 확인 못 함')

    def attach(self, name):
        self._wait_state(name, 'attached', self.attach_pub[name])

    def detach(self, name):
        self._wait_state(name, 'detached', self.detach_pub[name])

    def spawn_empty(self, color):
        if not self.spawn_cli.wait_for_service(timeout_sec=3.0):
            self.get_logger().warn('팔레트 스포너가 없어 빈 팔레트를 못 만듦 (미션은 계속)')
            return
        fut = self.spawn_cli.call_async(SpawnPallet.Request(color=color))
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 15.0:
            time.sleep(0.1)
        res = fut.result() if fut.done() else None
        if res is None or not res.success:
            self.get_logger().warn(f'빈 팔레트 스폰 실패: {res.message if res else "응답 없음"} (미션은 계속)')
        else:
            self.get_logger().info(f'빈 팔레트 스폰: {res.pallet_name}')

    @staticmethod
    def nav_pose(x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return pose

    def stop_navigation_for_handoff(self, handle, result, what, allow_return_patience=False):
        started = time.monotonic()
        handle.cancel_goal_async()
        # Hold still until Nav2 reports a terminal result, even if a safety
        # pause clears before the previous controller finishes canceling.
        while not result.done() and time.monotonic() - started < 5.0:
            self.stop()
        self.stop()
        if not result.done():
            raise Aborted(f'{what}: 이전 Nav2 목표 종료를 확인하지 못함')
        outcome = result.result()
        if outcome.status not in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_SUCCEEDED):
            if not (allow_return_patience and self.is_controller_patience_abort(outcome)):
                raise Aborted(f'{what}: 이전 Nav2 목표 종료를 확인하지 못함')
        self.get_logger().info(f'{what}: 이전 Nav2 목표 종료 확인 ({time.monotonic() - started:.2f}초)')
        return outcome

    @staticmethod
    def is_controller_patience_abort(outcome):
        return (outcome.status == GoalStatus.STATUS_ABORTED
                and outcome.result.error_code == FollowPath.Result.PATIENCE_EXCEEDED)

    def wait_for_pedestrian_after_abort(self):
        # Nav2 can abort before the next camera frame confirms the pedestrian.
        # Hold zero during that brief gap; an unconfirmed obstacle stays a failure.
        deadline = time.monotonic() + 2.0
        while not self.halt['safety'] and time.monotonic() < deadline:
            self.check_cancel()
            self.stop()
        self.check_cancel()
        return self.halt['safety']

    def nav_to(self, x, y, yaw, what, outbound_handoff=False, pickup_handoff=False,
               waypoint_handoff_deg=None, waypoint_handoff_distance=0.20,
               straight_start=None, fixed_poses=None):
        """Nav2로 (x, y, yaw)까지. 안전 정지·비상정지가 켜지면 목표를 취소하고 기다렸다가 같은 목표를 다시 보낸다
        (Nav2는 멈춘 채 10초가 지나면 '진행 없음'으로 실패하고 복구 동작을 하므로 그냥 두지 않음)."""
        if pickup_handoff:
            self.wait_while_halted()
            rx, ry, ryaw = self.pose(self.robot)
            if (math.hypot(rx - x, ry - y) < 0.12
                    and abs(wrap(yaw - ryaw)) < math.radians(10)):
                self.get_logger().info(f'{what}: 실제 위치가 이미 진입점 허용 범위 내')
                return
        client = self.nav
        if straight_start is None and fixed_poses is None:
            # Replan with one obstacle-map refresh and no recovery motion.
            goal = NavigateToPose.Goal(pose=self.nav_pose(x, y, yaw), behavior_tree=self.nav_tree)
        else:
            # Let the Nav2 controller check obstacles on the prescribed path.
            client = self.path_follower
            poses = fixed_poses
            if poses is None:
                sx, sy = straight_start
                steps = max(1, math.ceil(math.hypot(x - sx, y - sy) / 0.05))
                poses = [self.nav_pose(sx + (x - sx) * i / steps, sy + (y - sy) * i / steps, yaw)
                         for i in range(steps + 1)]
            path = Path(header=poses[0].header, poses=poses)
            goal = FollowPath.Goal(path=path, controller_id='FollowPath')
        if not client.wait_for_server(timeout_sec=10.0):
            raise Aborted('Nav2 주행 서버가 없음')
        t0 = time.monotonic()
        resumed = False
        retried_tf = False
        retried_pedestrian = False
        return_curve = self.stage == 'RETURN' and fixed_poses is not None
        turn_budget = NavTurnBudget(self.pose(self.robot))
        while True:
            t0 += self.wait_while_halted()
            self.check_cancel()
            if resumed and not return_curve:
                # 멈추는 사이 목표 바로 옆까지 와 있으면 Nav2를 다시 부르지 않는다: 출발점 ≈ 목표면 경로 계획이
                # 빈 경로를 내서 실패함 ("plan has 0 poses", 2026-12-02 노랑 출고장 앞). 방향만 맞춘다
                rx, ry, _ = self.pose(self.robot)
                if math.hypot(rx - x, ry - y) < 0.35:
                    self.get_logger().info(f'{what}: 이미 목표 {math.hypot(rx - x, ry - y) * 100:.0f} cm 앞 → 방향만 맞춤')
                    self.rotate_to(yaw)
                    return
            send = client.send_goal_async(goal)
            ts = time.monotonic()
            while not send.done():
                if time.monotonic() - ts > 10.0:
                    raise Aborted(f'{what}: Nav2가 목표를 받지 않음')
                time.sleep(0.05)
            handle = send.result()
            if not handle.accepted:
                raise Aborted(f'{what}: Nav2가 목표를 거절함')
            res = handle.get_result_async()
            paused = False
            while not res.done():
                if self.gh.is_cancel_requested or time.monotonic() - t0 > self.p('nav_timeout'):
                    handle.cancel_goal_async()
                    time.sleep(0.5)
                    if self.gh.is_cancel_requested:
                        raise Aborted('취소됨')
                    rx, ry, ryaw = self.pose(self.robot)
                    raise Aborted(f'{what}: Nav2 시간 초과, 실제 위치 '
                                  f'({rx:.2f}, {ry:.2f}, {math.degrees(ryaw):.0f}°), '
                                  f'목표 ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)')
                if self.halted():
                    outcome = self.stop_navigation_for_handoff(
                        handle, res, what, allow_return_patience=return_curve)
                    paused = outcome.status != GoalStatus.STATUS_ABORTED
                    break
                try:
                    robot_pose = self.pose(self.robot)
                except Aborted:
                    handle.cancel_goal_async()
                    raise
                if turn_budget.exceeded(robot_pose):
                    handle.cancel_goal_async()
                    # Keep issuing the higher-priority zero command while
                    # Nav2 processes the cancellation.
                    deadline = time.monotonic() + 5.0
                    while not res.done() and time.monotonic() < deadline:
                        self.stop()
                    raise Aborted(f'{what}: 제자리 누적 회전 150° 제한')
                if outbound_handoff or pickup_handoff or waypoint_handoff_deg is not None:
                    rx, ry, ryaw = robot_pose
                    distance = math.hypot(rx - x, ry - y)
                    angle = abs(wrap(yaw - ryaw))
                    # End Nav2 in the open staging area before position and
                    # heading corrections start chasing each other near goal.
                    # For the pickup, hand off only on the open side of the
                    # dock and close to its centerline. Existing insertion
                    # alignment still checks the pallet's actual location.
                    pickup_ok = (pickup_handoff and distance < 0.35 and abs(rx - x) < 0.12
                                 and ry >= y - 0.08 and angle < math.radians(20))
                    outbound_ok = outbound_handoff and distance < 0.70 and angle < math.radians(30)
                    # These waypoints lead to another checked Nav2 segment.
                    waypoint_ok = (waypoint_handoff_deg is not None
                                   and distance < waypoint_handoff_distance
                                   and angle < math.radians(waypoint_handoff_deg))
                    if pickup_ok or outbound_ok or waypoint_ok:
                        self.stop_navigation_for_handoff(handle, res, what)
                        self.get_logger().info(
                            f'{what}: 실제 위치로 정밀 정렬 인계 ({distance:.2f} m, '
                            f'{math.degrees(angle):.0f}°)')
                        return
                time.sleep(0.1)
            if paused:
                resumed = True
                continue                                # 기다렸다가 같은 목표를 다시 보냄
            outcome = res.result()
            if outcome.status != GoalStatus.STATUS_SUCCEEDED:
                if (return_curve and not retried_pedestrian
                        and self.is_controller_patience_abort(outcome)
                        and self.wait_for_pedestrian_after_abort()):
                    # The loop waits for the safety gate to clear, then sends
                    # the identical FollowPath goal and retains the turn budget.
                    retried_pedestrian = True
                    self.get_logger().info(f'{what}: 보행자 확인, 통과 후 같은 복귀 경로 한 번 재시도')
                    continue
                detail = outcome.result.error_msg
                tf_delay = ('extrapolation into the future' in detail.lower()
                            or outcome.result.error_code in (
                                FollowPath.Result.TF_ERROR, ComputePathToPose.Result.TF_ERROR))
                if outcome.status == GoalStatus.STATUS_ABORTED and tf_delay and not retried_tf:
                    # Keep the same goal and the same turn budget. A TF gap
                    # gets one retry; collision and progress failures do not.
                    retried_tf = True
                    self.get_logger().warning(f'{what}: TF 수신 지연, 같은 목표로 한 번 재시도 ({detail})')
                    deadline = time.monotonic() + 0.25
                    while time.monotonic() < deadline:
                        self.check_cancel()
                        self.stop()
                    continue
                rx, ry, ryaw = self.pose(self.robot)
                raise Aborted(f'{what}: Nav2 주행 실패 (상태 {outcome.status}), 실제 위치 '
                              f'({rx:.2f}, {ry:.2f}, {math.degrees(ryaw):.0f}°), '
                              f'목표 ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)'
                              + (f': {detail}' if detail else ''))
            if outbound_handoff:
                _, _, actual_yaw = self.pose(self.robot)
                if abs(wrap(yaw - actual_yaw)) > math.radians(30):
                    raise Aborted(f'{what}: 하역 방향 30° 범위에 진입하지 못함')
            return


def main():
    rclpy.init()
    node = FetchZoneServer()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
