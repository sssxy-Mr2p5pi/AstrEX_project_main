#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/ros_env.sh"
cd "$JETMAX_ROOT"
# A running physics clock is required before controller activation.
python3 -B - <<'WAIT_FOR_JETMAX_STATE'
import math,time
import rclpy
from sensor_msgs.msg import JointState
rclpy.init(); node=rclpy.create_node('jetmax_startup_feedback_gate'); stamps=[]
def receive(msg):
    stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
    if (len(msg.position)==len(msg.name)==len(msg.velocity) and msg.name and
        all(math.isfinite(x) for x in list(msg.position)+list(msg.velocity)) and
        (not stamps or stamp>stamps[-1])):stamps.append(stamp)
subscription=node.create_subscription(JointState,'/jetmax_sim/joint_states_raw',receive,10)
end=time.monotonic()+90.
while len(stamps)<5 and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
node.destroy_node();rclpy.shutdown()
if len(stamps)<5:raise SystemExit('Missing advancing joint feedback from the simulator')
WAIT_FOR_JETMAX_STATE
exec ros2 launch jetmax_sim_bridge simulation.launch.py "$@"
