#!/usr/bin/env python3
"""Synthetic feedback / no goals / no final gate controller-startup smoke test."""
import json,os,signal,subprocess,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from rosgraph_msgs.msg import Clock
from control_msgs.action import FollowJointTrajectory,ParallelGripperCommand
from controller_manager_msgs.srv import ListControllers
from jetmax_sim_bridge.configuration import validate_generated_config
ROOT=Path(__file__).resolve().parents[4]

def main():
    assert ROOT==Path('/home/sssxy/Projects/AstrEX_worktrees/jetmax-ros2-isaac')
    validate_generated_config(ROOT)
    if os.environ.get('ROS_DOMAIN_ID')!='71': raise RuntimeError('wrong ROS domain')
    evidence=ROOT/'dev/jetmax/evidence/s3'; run=str(time.time_ns()); log=(evidence/('stack-offline-'+run+'.log')).open('w')
    proc=subprocess.Popen(['ros2','launch','jetmax_sim_bridge','simulation.launch.py'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    row={'kind':'OFFLINE_SYNTHETIC_FEEDBACK_NO_GOALS_NO_ACTUATION','run_id':run,'status':'FAIL'}; node=None
    try:
        rclpy.init(); node=Node('jetmax_offline_stack_probe')
        raw=node.create_publisher(JointState,'/jetmax_sim/joint_states_raw',10); clock=node.create_publisher(Clock,'/clock',10)
        manager=node.create_client(ListControllers,'/jetmax_sim/controller_manager/list_controllers')
        arm=ActionClient(node,FollowJointTrajectory,'/jetmax_sim/arm_controller/follow_joint_trajectory')
        gripper=ActionClient(node,ParallelGripperCommand,'/jetmax_sim/gripper_controller/gripper_cmd')
        q=json.loads((ROOT/'dev/jetmax/work/config/robot_profile.json').read_text())['initial_joint_positions']
        started=time.monotonic(); pending=None
        while time.monotonic()-started<30.:
            stamp=20.+time.monotonic()-started; sec=int(stamp); msg=JointState(); msg.header.stamp.sec=sec
            msg.header.stamp.nanosec=int((stamp-sec)*1e9); msg.name=list(q); msg.position=list(q.values()); msg.velocity=[0.]*len(q)
            clk=Clock(); clk.clock=msg.header.stamp; clock.publish(clk); raw.publish(msg)
            rclpy.spin_once(node,timeout_sec=.02)
            if manager.service_is_ready() and pending is None: pending=manager.call_async(ListControllers.Request())
            if pending is not None and pending.done():
                states={c.name:c.state for c in pending.result().controller}; pending=None; row['controllers']=states
                if all(states.get(n)=='active' for n in ('joint_state_broadcaster','arm_controller','gripper_controller')) and arm.server_is_ready() and gripper.server_is_ready():
                    row.update(status='PASS',arm_action_ready=True,gripper_action_ready=True,goals_submitted=0,final_gate_present=False); break
            if proc.poll() is not None: raise RuntimeError('launch exited')
        if row['status']!='PASS': row['error']='CONTROLLER_ACTION_STARTUP_TIMEOUT'
    except Exception as exc: row['error']=str(exc)
    finally:
        if node is not None: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        if proc.poll() is None:
            os.killpg(proc.pid,signal.SIGINT)
            try: proc.wait(timeout=8.)
            except subprocess.TimeoutExpired: os.killpg(proc.pid,signal.SIGTERM); proc.wait(timeout=5.)
        log.close(); (evidence/('stack-offline-'+run+'.json')).write_text(json.dumps(row,indent=2)+'\n'); print(json.dumps(row,indent=2))
    return 0 if row['status']=='PASS' else 1
if __name__=='__main__': raise SystemExit(main())
