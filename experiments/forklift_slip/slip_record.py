"""반출 중 상자 미끄러짐 측정: 상자·팔레트 위치, pallet_weights, 반출 단계를 jsonl로 기록하고 계산한다.

기록 (전체 시뮬레이션이 떠 있고 상자를 실은 뒤, 반출 요청 전에 켠다. ROS source 후)
  python3 experiments/forklift_slip/slip_record.py record experiments/forklift_slip/blue.jsonl
  → 다른 터미널에서 ros2 service call /sort_manager/fetch_blue std_srvs/srv/Trigger
  → 하역(DROP)이 끝나면 Ctrl-C. jsonl은 Git에서 제외된다
계산
  python3 experiments/forklift_slip/slip_record.py analyze experiments/forklift_slip/blue.jsonl pallet_blue_0

미끄러짐 = 팔레트 기준 상자 위치(x, y)의 변화. LIFT 직전 마지막 기록과,
팔레트가 2 m 넘게 이동한 뒤 처음 바닥 높이로 돌아온 기록을 비교한다.
"""
import json, math, signal, sys, time


def record(out):
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from std_msgs.msg import String
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GzNode
    f = open(out, 'a', buffering=1)
    last = {'t': 0.0}

    def on_poses(msg):
        now = time.time()
        if now - last['t'] < 0.5:
            return
        last['t'] = now
        poses = {}
        for p in msg.pose:
            if p.name.startswith(('box_', 'pallet_')):
                q = p.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                poses[p.name] = [p.position.x, p.position.y, p.position.z, yaw]
        f.write(json.dumps({'t': now, 'poses': poses}) + '\n')

    gz = GzNode()
    assert gz.subscribe(Pose_V, '/world/factory/dynamic_pose/info', on_poses)
    rclpy.init()
    n = rclpy.create_node('slip_record')
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for topic in ('/sort_manager/pallet_weights', '/sort_manager/fetch_status'):
        n.create_subscription(String, topic, lambda m, t=topic: f.write(json.dumps(
            {'t': time.time(), 'topic': t, 'data': json.loads(m.data)}) + '\n'), latched)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def in_frame(box, pal):
    dx, dy = box[0] - pal[0], box[1] - pal[1]
    c, s = math.cos(-pal[3]), math.sin(-pal[3])
    return dx * c - dy * s, dx * s + dy * c, box[2] - pal[2], wrap(box[3] - pal[3])


def analyze(path, pallet):
    rows = [json.loads(l) for l in open(path)]
    stages = [(r['t'], r['data'].get('stage')) for r in rows if r.get('topic', '').endswith('fetch_status')]
    print('stages:', [s for _, s in stages])
    t_lift = next((t for t, s in stages if s == 'LIFT'), None)
    assert t_lift, 'no LIFT stage recorded'
    samples = [r for r in rows if 'poses' in r and pallet in r['poses']]
    before = [r for r in samples if r['t'] < t_lift][-1]
    z0 = before['poses'][pallet][2]
    # grounded after the trip: pallet back near its start height and moved > 2 m
    p0 = before['poses'][pallet]
    after = next((r for r in samples if r['t'] > t_lift
                 and abs(r['poses'][pallet][2] - z0) < 0.01
                 and math.hypot(r['poses'][pallet][0] - p0[0], r['poses'][pallet][1] - p0[1]) > 2.0), None)
    if after is None:
        print('하역 미확인: LIFT 뒤 바닥에 내려놓은 기록이 없어 미끄러짐을 계산할 수 없음')
        return None
    boxes = [b for b in before['poses'] if b.startswith('box_')
             and math.hypot(before['poses'][b][0] - p0[0], before['poses'][b][1] - p0[1]) < 0.5]
    print(f'pallet {pallet}: before t={before["t"]:.1f}, after t={after["t"]:.1f}, boxes={len(boxes)}')
    worst = 0.0
    for b in sorted(boxes):
        a, c = in_frame(before['poses'][b], p0), in_frame(after['poses'][b], after['poses'][pallet])
        d = math.hypot(c[0] - a[0], c[1] - a[1]) * 1000
        worst = max(worst, d)
        print(f'  {b}: slip {d:.1f} mm, dz {(c[2] - a[2]) * 1000:+.1f} mm, dyaw {math.degrees(wrap(c[3] - a[3])):+.2f} deg')
    print(f'max slip {worst:.1f} mm')
    return worst


if __name__ == '__main__':
    if sys.argv[1] == 'record':
        record(sys.argv[2])
    else:
        analyze(sys.argv[2], sys.argv[3])
