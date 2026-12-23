"""Reproduce the Gazebo forklift speed-limit and pallet round-trip test."""
import argparse
import json
import math
import os
import time
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from nav2_msgs.msg import SpeedLimit
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool,String
from std_srvs.srv import Trigger
from factory_interfaces.msg import Inventory
from factory_interfaces.srv import StartSorting
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode,SubscribeOptions
from safety_monitor.cmd_vel_gate import LIMIT_QOS,LATCHED
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('output', type=Path, help='새 시험 로그 폴더')
parser.add_argument('--external-load', action='store_true',
                    help='실제 하중 노드를 구독하며 가짜 하중 발행과 별도 20%% 시험 생략')
args = parser.parse_args()
if not os.environ.get('GZ_PARTITION') or os.environ.get('ROS_DOMAIN_ID', '0') == '0':
    parser.error('격리된 Gazebo GZ_PARTITION과 0이 아닌 ROS_DOMAIN_ID를 설정하세요.')
out = args.output
out.mkdir(parents=True)
rclpy.init(args=[])
n=rclpy.create_node('full_fetch_limit_check')
latest={}
state={'count':None,'stage':None,'phase':'FULL','limit':None,'blocked':None}
tx = {'person': 0.0}
if not args.external_load:
    tx['load'] = 60.0
t0=time.monotonic()
events=(out/'events.jsonl').open('w',buffering=1)
telemetry=(out/'telemetry.jsonl').open('w',buffering=1)
def at(): return round(time.monotonic()-t0,4)
def log(**kw): events.write(json.dumps(dict(t=at(),**kw),ensure_ascii=False)+'\n')
def take(key,value):
    now=time.monotonic()
    latest[key]=(now,value)
    telemetry.write(json.dumps(dict(t=round(now-t0,4),stage=state['stage'],phase=state['phase'],source=key,value=value))+'\n')
def speed(key):
    return lambda m:take(key,m.linear.x)
def flag(key,value):
    if state.get(key) != value:
        log(**{key: value})
    state[key]=value
def status(m):
    obj=json.loads(m.data)
    state['stage']=obj['stage']
    print('fetch:',obj['stage'],obj.get('detail',''),flush=True)
    log(fetch=obj)
q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(Inventory,'/inventory',lambda m:flag('count',int(m.counts[0])),q)
n.create_subscription(String,'/sort_manager/fetch_status',status,q)
n.create_subscription(SpeedLimit, '/speed_limit', lambda m:flag('limit', m.speed_limit), 10)
def actual_load(message):
    if message.percentage and math.isfinite(message.speed_limit) and 0 <= message.speed_limit <= 100:
        flag('actual_load', message.speed_limit)
        latest['actual_load_at'] = time.monotonic()

if args.external_load:
    n.create_subscription(SpeedLimit, '/forklift/limit/load', actual_load, LIMIT_QOS)
n.create_subscription(Bool,'/cmd_vel_gate/blocked',lambda m:flag('blocked',m.data),LATCHED)
for name,topic in [('nav','/cmd_vel_drive'),('mission','/cmd_vel_mission'),('mux','/cmd_vel_mux'),('final','/cmd_vel')]:
    n.create_subscription(Twist,topic,speed(name),10)
n.create_subscription(Odometry,'/odom',lambda m:take('odom',m.twist.twist.linear.x),qos_profile_sensor_data)
n.create_subscription(Clock,'/clock',lambda m:latest.update(sim=m.clock.sec+m.clock.nanosec/1e9),qos_profile_sensor_data)
pose={}
gz=GzNode()
opts=SubscribeOptions()
opts.msgs_per_sec=12
def poses(msg):
    for p in msg.pose:
        if p.name=='forklift':
            q=p.orientation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            pose['robot']=(p.position.x,p.position.y,yaw,time.monotonic())
            return
assert gz.subscribe(Pose_V,'/world/factory/dynamic_pose/info',poses,opts)
sources={key:n.create_publisher(SpeedLimit,'/forklift/limit/'+key,LIMIT_QOS) for key in tx}
mission=n.create_publisher(Twist,'/cmd_vel_mission',10)
sort=n.create_client(StartSorting,'/sort_manager/start')
fetch=n.create_client(Trigger,'/sort_manager/fetch_blue')
sent=-1.
movement=None
def tick():
    global sent
    now=time.monotonic()
    if now-sent>=.1:
        for key, val in tx.items():sources[key].publish(SpeedLimit(percentage=True,speed_limit=val))
        if movement is not None:
            cmd=Twist()
            cmd.linear.x=movement
            mission.publish(cmd)
        sent=now
    rclpy.spin_once(n,timeout_sec=.03)
def until(check,sec):
    end=time.monotonic()+sec
    while not check() and time.monotonic()<end:tick()
    return check()
def timed(sec):
    end=time.monotonic()+sec
    until(lambda:time.monotonic()>=end,sec+.3)
def call(client,req):
    f=client.call_async(req)
    assert until(f.done,12),'service reply timed out'
    print(f.result(),flush=True)
    return f.result()
def load_ready():
    if args.external_load:
        # Discover the actual publisher without competing with it on the topic.
        return time.monotonic() - latest.get('actual_load_at', -math.inf) <= 1.0
    return state['limit'] == 60

try:
    assert until(lambda:sort.service_is_ready() and fetch.service_is_ready() and state['count']==0
                 and load_ready() and state['blocked'] is False and pose.get('robot'),100),state
    publishers=sorted(i.node_name for i in n.get_publishers_info_by_topic('/speed_limit'))
    assert publishers==['cmd_vel_gate'],publishers
    assert call(sort,StartSorting.Request(target_count=1)).accepted
    assert until(lambda:state['count']==1,100),state
    assert call(fetch,Trigger.Request()).success
    assert until(lambda:state['stage'] in ('DONE','FAILED','CANCELED'),650),state
    print('FULL',state,pose.get('robot'),flush=True)
    log(full=dict(state),pose=pose.get('robot'))
    assert state['stage']=='DONE' and state['count']==0,state
    park=pose['robot']
    assert abs(park[0]+8)<.15 and abs(park[1]+4)<.15 and abs(park[2])<.16,park
    timed(.6)
    def pose_test(pred):
        p=pose.get('robot')
        if not p or time.monotonic()-p[3]>.75 or abs(p[1]-park[1])>.12 or abs(p[2]-park[2])>.16:
            raise RuntimeError(f'parking line deviation or stale pose: {p}')
        return pred(p[0])
    if args.external_load:
        print('External load round trip complete. See events.jsonl for source and merged limit transitions.')
        raise SystemExit(0)
    state['phase']='CAP20_FORWARD'
    tx['load']=20.
    assert until(lambda:state['limit']==20 and state['blocked'] is False,4),state
    movement=.30
    assert until(lambda:pose_test(lambda x:x>=park[0]+.50),15)
    movement=0.
    timed(.45)
    log(phase=state['phase'],pose=pose['robot'])
    state['phase']='CAP20_REVERSE'
    movement=-.30
    assert until(lambda:pose_test(lambda x:x<=park[0]+.025),15)
    movement=0.
    timed(.55)
    log(phase=state['phase'],pose=pose['robot'])
    snapshots=[json.loads(line) for line in (out/'telemetry.jsonl').read_text().splitlines()]
    for name,cap in [('FULL',.6),('CAP20_FORWARD',.2),('CAP20_REVERSE',.2)]:
        rows=[r for r in snapshots if r['phase']==name]
        peaks={key:max([abs(r['value']) for r in rows if r['source']==key],default=0.) for key in ('nav','mission','mux','final','odom')}
        print(name,'absolute speed peaks',peaks,flush=True)
        assert .05<peaks['final']<=cap+1e-5,(name,peaks)
        if name!='FULL':
            assert peaks['mission']>.29 and peaks['final']>.195,(name,peaks)
            assert any(r['source']=='odom' and (r['value'] if name.endswith('FORWARD') else -r['value'])>.07 for r in rows)
    print('PARK_RETURN',pose['robot'],flush=True)
finally:
    # Zero only our optional direct parking command. During a failed mission,
    # publishing on its high-priority channel could preempt its own stop handling.
    if movement is not None:
        mission.publish(Twist())
    events.close()
    telemetry.close()
    n.destroy_node()
    rclpy.shutdown()
