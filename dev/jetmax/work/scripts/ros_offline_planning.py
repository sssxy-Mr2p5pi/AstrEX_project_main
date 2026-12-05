#!/usr/bin/env python3
"""Offline MoveIt exercise using explicitly synthetic stationary joint feedback.
No Isaac, controllers, final gate or execution is started. Records planning only.
"""
import json,os,signal,subprocess,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rosgraph_msgs.msg import Clock
from jetmax_sim_bridge.core import RobotProfile,StateCache
from jetmax_sim_bridge.moveit_adapter import MoveItAdapter
from jetmax_sim_bridge.configuration import validate_generated_config
ROOT=Path(__file__).resolve().parents[4]

def main():
    assert ROOT==Path('/home/sssxy/Projects/AstrEX_worktrees/jetmax-ros2-isaac')
    validate_generated_config(ROOT)
    if os.environ.get('ROS_DOMAIN_ID')!='71': raise RuntimeError('wrong ROS domain')
    evidence=ROOT/'dev/jetmax/evidence/s3'; run=str(time.time_ns()); log=(evidence/('moveit-offline-'+run+'.log')).open('w')
    config=ROOT/'dev/jetmax/work/config'; profile=RobotProfile.load(str(config/'robot_profile.json'))
    proc=subprocess.Popen(['ros2','run','moveit_ros_move_group','move_group','--ros-args','-r','__ns:=/jetmax_sim',
        '--params-file',str(config/'ros_moveit.yaml')],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    node=None; rows=[]
    try:
        rclpy.init(); node=Node('jetmax_offline_planning_probe'); node.set_parameters([rclpy.parameter.Parameter('use_sim_time',value=True)])
        raw=node.create_publisher(JointState,'/jetmax_sim/joint_states_raw',10); clock=node.create_publisher(Clock,'/clock',10)
        state=StateCache(profile); adapter=MoveItAdapter(node,profile); q=profile.raw['initial_joint_positions']; started=time.monotonic()
        def spin():
            stamp=10.+time.monotonic()-started; sec=int(stamp); msg=JointState()
            msg.header.stamp.sec=sec; msg.header.stamp.nanosec=int((stamp-sec)*1e9)
            msg.name=list(q); msg.position=list(q.values()); msg.velocity=[0.]*len(q)
            clk=Clock(); clk.clock=msg.header.stamp; clock.publish(clk); raw.publish(msg)
            state.update(msg.name,msg.position,msg.velocity,stamp,time.monotonic()); rclpy.spin_once(node,timeout_sec=.02)
        deadline=time.monotonic()+25.
        while not all(s.service_is_ready() for s in (adapter.planner,adapter.apply,adapter.get_scene)):
            spin()
            if proc.poll() is not None: raise RuntimeError('move_group exited')
            if time.monotonic()>deadline: raise TimeoutError('MoveIt services unavailable')
        for _ in range(20): spin()
        cases=[('static_obstacle_joint_goal',{'objects':[{'id':'offline_obstacle','shape':'box','dimensions':[.04,.04,.12],
                'position':[.42,.15,.21]}]},True),
               ('blocking_obstacle_rejected',{'objects':[{'id':'offline_blocker','shape':'box','dimensions':[.6,.6,.6],
                'position':[.15,0.,.25]}]},False)]
        for label,scene,expect in cases:
            completed=[]; target={n:0. for n in profile.arm_joint_names}; target['arm_base']=.05
            adapter.plan({'joint_targets':target,'scene':scene},state,lambda result,error:completed.append((result,error)))
            deadline=time.monotonic()+8.
            while not completed:
                spin()
                if time.monotonic()>deadline: raise TimeoutError('Planning callback deadline')
            result,error=completed[0]
            row={'case':label,'expect_plan':expect,'error':error,'status':'PASS' if bool(result)==expect else 'FAIL',
                 'source':'synthetic_stationary_joint_feedback','physical_complete':False}
            if result:
                state.validate_trajectory(result['summary'],time.monotonic())
                row.update({k:v for k,v in result.items() if k!='trajectory'})
            rows.append(row)
        return 0 if all(x['status']=='PASS' for x in rows) else 1
    except Exception as exc:
        rows.append({'status':'FAIL','error':str(exc),'physical_complete':False}); return 1
    finally:
        if node is not None: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        if proc.poll() is None:
            os.killpg(proc.pid,signal.SIGINT)
            try: proc.wait(timeout=8.)
            except subprocess.TimeoutExpired: os.killpg(proc.pid,signal.SIGTERM); proc.wait(timeout=5.)
        log.close()
        result={'kind':'OFFLINE_PLANNING_ONLY','run_id':run,'profile_hash':profile.profile_hash,'results':rows}
        (evidence/('moveit-offline-'+run+'.json')).write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result,indent=2))
if __name__=='__main__': raise SystemExit(main())
