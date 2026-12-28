"""하중 노드: 팔레트 붙음 상태와 상자 무게로 빈차·적재·측정 불가를 판단해 하중과 속도 제한을 보낸다 (docs/INTERFACES.md 6장).

  /forklift/pallet/<이름>/state (std_msgs/String, "attached"/"detached", 바뀔 때만) ──▶ [이 노드] ──▶ /forklift/load (LoadState)
  /sort_manager/pallet_weights (std_msgs/String JSON, 약 1 Hz) ──────────────────────▶            ──▶ /forklift/limit/load (SpeedLimit, %)

시작할 때 붙음 상태를 놓쳤거나 운반 중에 다시 켜졌으면 Gazebo 실제 위치로 포크 위 팔레트를 찾아 복원한다.
팔레트 스포너와 같은 이유로 sim time을 쓰지 않는다(time.monotonic).
"""
import json
import math
import os
import time
import xml.etree.ElementTree as ET

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from factory_interfaces.msg import LoadState
from forklift_mission.pallet_spawner import FORK_CENTER_X, ON_FORK_DIST
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from gz.transport13 import SubscribeOptions
from nav2_msgs.msg import SpeedLimit
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

LOAD_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.VOLATILE, reliability=ReliabilityPolicy.RELIABLE)
# [%] Nav2 최고 속도(1.0 m/s) 기준, 0 = 제한 없음 (Gazebo 초기 시험값, INTERFACES 6.5)
LIMIT_PERCENT = {LoadState.STATE_EMPTY: 0.0, LoadState.STATE_LOADED: 60.0, LoadState.STATE_UNKNOWN: 40.0}
EXTRA_GRACE = 3.0   # [s] 교체 팔레트가 잠깐 붙는 것을 무시하는 시간 (임시값, 부착 시간을 잰 뒤 재검토)

WEIGHTS_TIMEOUT = 3.0   # [s] 이보다 오래된 pallet_weights는 안 씀 (12/23 기록의 수신 간격 최대 1.14초)


def pallet_mass(path):
    """팔레트 SDF의 링크 질량 합 [kg]. 읽을 수 없으면 None."""
    try:
        masses = [float(m.text) for m in ET.parse(path).iterfind('.//inertial/mass')]
    except (OSError, ET.ParseError, TypeError, ValueError):
        return None
    return sum(masses) if masses else None


def box_mass(weights, name):
    """pallet_weights JSON에서 model이 name인 항목의 상자 무게 [kg]. 모르면 None."""
    try:
        total = next(p['total_kg'] for p in json.loads(weights)['pallets'].values() if p['model'] == name)
        return float(total) if 0 <= total < math.inf else None
    except (StopIteration, ValueError, KeyError, TypeError, AttributeError):
        return None


def pallets_on_fork(poses, pallets):
    """Gazebo 위치 {모델: (x, y, yaw)}에서 포크 위에 있는 팔레트 이름. 지게차가 아직 없으면 None."""
    if 'forklift' not in poses:
        return None
    x, y, yaw = poses['forklift']
    fork = (x + FORK_CENTER_X * math.cos(yaw), y + FORK_CENTER_X * math.sin(yaw))
    return [n for n in pallets if n in poses and math.dist(poses[n][:2], fork) < ON_FORK_DIST]


class LoadJudge:
    """붙음 상태 → (state, pallet, load_kg, reason). ROS 없이 시험할 수 있게 노드와 나눔."""

    def __init__(self, pallet_kg):
        self.pallet_kg = pallet_kg
        self.attached = {}    # 이름 → (붙은 시각, 들기 직전 상자 무게). 붙은 순서라 첫 번째가 실은 팔레트
        self.known = False
        self.weights = None   # (마지막 pallet_weights JSON, 받은 시각)

    def on_weights(self, data, now):
        self.weights = (data, now)

    def restore(self, on_fork, now):
        """붙음 상태를 아직 못 받았을 때만. 들기 직전 무게는 알 수 없으므로 포크 위에 있으면 측정 불가가 된다."""
        if not self.known:
            self.attached = {name: (now, None) for name in on_fork}
            self.known = True

    def on_state(self, name, data, now):
        if data == 'attached':
            # 들고 나면 그 색의 model이 비거나 새 팔레트로 바뀌므로 붙는 순간의 값을 저장해 하역까지 쓴다
            fresh = self.weights and now - self.weights[1] <= WEIGHTS_TIMEOUT
            if self.attached.get(name, (0, None))[1] is None:   # 복원한 팔레트가 실제로 붙으면 무게를 채움
                self.attached[name] = (now, box_mass(self.weights[0], name) if fresh else None)
        elif data == 'detached':
            # A single detach cannot establish that all forks are empty after restart.
            # Wait for Gazebo's initial snapshot if no attachment state is known yet.
            if not self.known:
                return
            self.attached.pop(name, None)
        else:
            return
        self.known = True

    def judge(self, now):
        if not self.known:
            return LoadState.STATE_UNKNOWN, '', -1.0, '붙음 상태 대기'
        if not self.attached:
            return LoadState.STATE_EMPTY, '', 0.0, ''
        (name, (_, total_kg)), *extras = self.attached.items()
        if any(now - since > EXTRA_GRACE for _, (since, _) in extras):
            return LoadState.STATE_UNKNOWN, name, -1.0, '팔레트 2개 부착'
        if self.pallet_kg is None:
            return LoadState.STATE_UNKNOWN, name, -1.0, '팔레트 질량 모름'
        if total_kg is None:
            return LoadState.STATE_UNKNOWN, name, -1.0, '상자 무게 모름'
        return LoadState.STATE_LOADED, name, self.pallet_kg + total_kg, ''


class LoadNode(Node):
    def __init__(self):
        super().__init__('load_node')
        share = get_package_share_directory('factory_gazebo')
        with open(os.path.join(share, 'config', 'zone_poses.yaml')) as f:
            zones = yaml.safe_load(f)
        mass = pallet_mass(os.path.join(share, 'models', 'quarter_pallet', 'model.sdf'))
        self.judge = LoadJudge(mass)
        self.last = None
        self.pub = self.create_publisher(LoadState, '/forklift/load', LOAD_QOS)
        self.limit_pub = self.create_publisher(SpeedLimit, '/forklift/limit/load', LOAD_QOS)
        self.pallets = [zones['pallet_name_format'].format(color=color.lower(), gen=gen)
                        for color in zones['pallets'] for gen in range(zones['max_generations'])]
        for name in self.pallets:
            self.create_subscription(String, f'/forklift/pallet/{name}/state',
                                     lambda m, n=name: self.on_state(n, m.data), 10)
        self.on_fork = None    # gz 스레드가 채우고 publish()가 씀
        self.gz_node = GzNode()
        opts = SubscribeOptions()
        opts.msgs_per_sec = 2
        if not self.gz_node.subscribe(Pose_V, '/world/factory/dynamic_pose/info', self.on_poses, opts):
            self.get_logger().error('Gazebo 위치 토픽 구독 실패')
        self.create_subscription(String, '/sort_manager/pallet_weights',
                                 lambda m: self.judge.on_weights(m.data, time.monotonic()), LOAD_QOS)
        # 기본 타이머는 시스템 시계가 뒤로 맞춰지면(WSL에서 약 2.3초씩) 그만큼 멈춰 받는 쪽이 만료로 본다
        self.create_timer(0.5, self.publish, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'하중 노드 시작: 팔레트 질량 {mass} kg')

    def on_state(self, name, data):
        now = time.monotonic()
        self.judge.on_state(name, data, now)
        if self.judge.judge(now) != self.last:
            self.publish()

    def on_poses(self, msg):
        if self.judge.known:
            return
        poses = {}
        for p in msg.pose:
            q = p.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            poses[p.name] = (p.position.x, p.position.y, yaw)
        self.on_fork = pallets_on_fork(poses, self.pallets)

    def publish(self):
        if not self.judge.known and self.on_fork is not None:
            self.judge.restore(self.on_fork, time.monotonic())
            self.get_logger().info(f'붙음 상태를 못 받아 Gazebo 위치로 복원: 포크 위 {self.on_fork or "없음"}')
        result = self.judge.judge(time.monotonic())
        if result != self.last:
            self.get_logger().info(f'하중 상태: {result}')
            self.last = result
        state, pallet, load_kg, reason = result
        msg = LoadState(state=state, pallet=pallet, load_kg=load_kg, reason=reason)
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)
        self.limit_pub.publish(SpeedLimit(header=msg.header, percentage=True, speed_limit=LIMIT_PERCENT[state]))


def main():
    rclpy.init()
    node = LoadNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
