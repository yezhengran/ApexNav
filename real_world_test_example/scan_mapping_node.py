"""Live scan map recording/health; launches receive-only sensors and mapper.

No CAN sender, trajectory server or exploration trigger. The independent scan
guard consumes the expiring health file. A new directory/session is mandatory.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def run(args):
    import numpy as np
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from cv_bridge import CvBridge
    from message_filters import Subscriber, TimeSynchronizer
    from sensor_msgs.msg import Image, PointCloud2
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String, Empty
    from sensor_msgs_py.point_cloud2 import read_points_numpy
    from trajectory_manager.msg import PolyTraj

    args.output.mkdir(parents=True, exist_ok=False)
    mount = json.loads(args.calibration.read_text())
    (args.output/'mount.json').write_text(json.dumps(mount, indent=2)+'\n')
    snapshot = args.output/'source-snapshot'; snapshot.mkdir()
    hashes = {}
    for filename in ('scan_mapping_node.py','tracer_scan.py','tracer_move_10cm.py',
                     'tracer_turn_10deg.py','sensor_node.py','can_odometry.py','sensor_geometry.py'):
        data = Path(__file__).with_name(filename).read_bytes()
        (snapshot/filename).write_bytes(data); hashes[filename]=hashlib.sha256(data).hexdigest()
    (args.output/'source-hashes.json').write_text(json.dumps(hashes, indent=2)+'\n')
    rclpy.init(); node = rclpy.create_node('tracer_scan_map_monitor'); bridge = CvBridge()
    clouds, observations, odometry = {}, [], []
    state = dict(sensor='waiting', depth_stamp=0., odom_stamp=0., map_stamp=0.,
                 processed_stamp=0., trajectories=0, stop=False, pose=None, last_saved=0.)
    failure, interrupted = None, False
    def stamp(msg): return msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
    def sensor(msg): state['sensor'] = json.loads(msg.data).get('state')
    def odom(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        state['odom_stamp'], state['pose'] = stamp(msg), [p.x, p.y]
        odometry.append([stamp(msg), p.x, p.y, q.z, q.w])
    def trajectory(_): state['trajectories'] += 1
    def stop(_): state['stop'] = True
    def cloud(msg, name):
        if msg.header.frame_id != 'world':
            state['stop'] = True; return
        clouds[name] = read_points_numpy(msg, field_names=['x','y','z'], skip_nans=True).copy()
        if name == 'occupied': state['map_stamp'] = time.time()
        if name == 'filtered_depth_cloud': state['processed_stamp'] = time.time()
    def paired(depth, pose):
        state['depth_stamp'] = stamp(depth)
        if stamp(depth)-state['last_saved'] < .2: return
        state['last_saved'] = stamp(depth)
        p, q = pose.pose.pose.position, pose.pose.pose.orientation
        observations.append((stamp(depth), bridge.imgmsg_to_cv2(depth, '16UC1').copy(),
                             [p.x,p.y,p.z,q.x,q.y,q.z,q.w]))
    node.create_subscription(String, '/real_world/sensor_status', sensor, 10)
    node.create_subscription(Odometry, '/localization/odom', odom, 10)
    node.create_subscription(PolyTraj, '/planning/trajectory', trajectory, 10)
    node.create_subscription(Empty, '/traj_server/stop', stop, 10)
    for name in ('occupied','occupied_inflate','free','unknown','filtered_depth_cloud'):
        node.create_subscription(PointCloud2, '/grid_map/'+name, lambda msg,n=name: cloud(msg,n),10)
    depth_sub = Subscriber(node, Image, '/real_world/normalized_depth', qos_profile=qos_profile_sensor_data)
    pose_sub = Subscriber(node, Odometry, '/real_world/sensor_pose', qos_profile=qos_profile_sensor_data)
    sync = TimeSynchronizer([depth_sub,pose_sub],20); sync.registerCallback(paired)
    planner = sensors = None; logs=[]; started=time.monotonic()
    def launch(command, name):
        log=(args.output/(name+'.log')).open('w'); logs.append(log)
        return subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    def write_health(status, publishers):
        # The occupancy visualization omits its maximum boundary row. Include
        # the current filtered depth obstacles as well, especially planar walls.
        obstacle=np.concatenate([clouds.get(name,np.empty((0,3)))
                                 for name in ('occupied','filtered_depth_cloud')])
        nearest=float(np.min(np.linalg.norm(obstacle[:,:2]-state['pose'],axis=1))) if len(obstacle) and state['pose'] else None
        record=dict(session=args.session,state=status,wall_time=time.time(),
                    depth_stamp=state['depth_stamp'],odom_stamp=state['odom_stamp'],
                    map_stamp=min(state['map_stamp'],state['processed_stamp']),
                    nearest_obstacle_m=nearest,motion_publishers=publishers,
                    trajectory_count=state['trajectories'],observations=len(observations))
        temporary=args.health.with_suffix('.tmp'); temporary.write_text(json.dumps(record))
        temporary.replace(args.health)
    try:
        planner=launch(['ros2','launch','exploration_manager','target_search_planner.launch.py',
                        'odom_topic:=/localization/odom',*[f'{name}:={value}' for name,value in
                            zip(('fx','fy','cx','cy'),args.intrinsics)]], 'planner')
        sensors=launch([sys.executable,'-m','real_world_test_example.sensor_node','--run',
                        '--calibration',str(args.calibration),'--allow-diagnostic-calibration',
                        '--output',str(args.output/'sensors'),'--seconds','115'], 'sensors')
        previous=0.
        while time.monotonic()-started < 110 and not args.finish.exists():
            rclpy.spin_once(node, timeout_sec=.01)
            if any(p.poll() is not None for p in (planner,sensors)):
                raise RuntimeError('Mapper or sensors exited')
            if state['stop'] or state['sensor']=='error' or state['trajectories']:
                raise RuntimeError('Sensor/trajectory stop or unexpected planned motion')
            if time.monotonic()-previous >= .08:
                previous=time.monotonic()
                publishers=[topic for topic,types in node.get_topic_names_and_types()
                            if any('Twist' in typ for typ in types) and node.count_publishers(topic)]
                if publishers: raise RuntimeError('Unexpected velocity publisher')
                write_health('mapping' if state['sensor']=='streaming' else 'waiting', publishers)
        if not args.finish.exists(): raise RuntimeError('Scan recording deadline')
    except KeyboardInterrupt:
        interrupted=True
    except Exception as exc:
        failure=type(exc).__name__+': '+str(exc)
    finally:
        write_health('stopped', [])
        for process in (sensors,planner):
            if process is not None and process.poll() is None:
                os.killpg(process.pid,signal.SIGINT)
                try: process.wait(timeout=8)
                except subprocess.TimeoutExpired: os.killpg(process.pid,signal.SIGKILL); process.wait()
        for log in logs: log.close()
        np.savez_compressed(args.output/'map-clouds.npz', **clouds)
        if observations:
            np.savez_compressed(args.output/'observations.npz',
                stamps=np.array([x[0] for x in observations]),depth=np.stack([x[1] for x in observations]),
                camera_poses=np.array([x[2] for x in observations]),odometry=np.array(odometry),
                intrinsics=np.array(args.intrinsics))
        summary=dict(error=failure,interrupted=interrupted,observations=len(observations),
                     odometry_samples=len(odometry),cloud_sizes={k:len(v) for k,v in clouds.items()},
                     trajectory_count=state['trajectories'],can_transmitter=False,navigation_success=False)
        (args.output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
        node.destroy_node(); rclpy.shutdown()
    print(json.dumps(summary,indent=2))
    return 1 if failure or interrupted else 0


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',action='store_true')
    for name in ('output','calibration','health','finish'):
        parser.add_argument('--'+name,type=Path)
    parser.add_argument('--session')
    parser.add_argument('--intrinsics',type=float,nargs=4,metavar=('FX','FY','CX','CY'))
    args=parser.parse_args(argv)
    if not args.run:
        print(json.dumps(dict(mode='offline-plan',starts_motion=False,uses_habitat=False)))
        return 0
    if not all((args.output,args.calibration,args.health,args.finish,args.session,args.intrinsics)):
        parser.error('Explicit output, calibration, health, finish, session and intrinsics required')
    if args.finish.exists(): parser.error('Finish marker already exists; choose a new session')
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    return run(args)


if __name__=='__main__':
    raise SystemExit(main())
