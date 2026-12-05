"""Read-only generation and user-acceptance checks across model revisions."""
import hashlib,json
from pathlib import Path
from .core import Rejected


def file_sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def validate_generated_config(root):
    root=Path(root); work=root/'dev/jetmax/work'; config=work/'config'
    manifest=root/'dev/jetmax/evidence/s3/generated_config.json'
    if not manifest.exists(): raise Rejected('ROS_CONFIGURATION_NOT_GENERATED')
    row=json.loads(manifest.read_text())
    if row.get('profile_sha256')!=file_sha256(config/'robot_profile.json'):
        raise Rejected('ROS_CONFIGURATION_STALE_PROFILE_REGENERATE')
    if row.get('source_urdf_sha256')!=file_sha256(work/'models/jetmax_composite/robot.urdf'):
        raise Rejected('ROS_CONFIGURATION_STALE_MODEL_REGENERATE')
    physics=config/'ros_physics_assumptions.json'
    if physics.exists() and row.get('physics_assumptions_sha256')!=file_sha256(physics):
        raise Rejected('ROS_CONFIGURATION_STALE_PHYSICS_REGENERATE')
    for name in ('ros_robot.urdf','ros_robot.srdf','controllers.yaml','ros_moveit.yaml'):
        if row.get('generated',{}).get(name)!=file_sha256(config/name):
            raise Rejected('ROS_CONFIGURATION_MODIFIED:'+name)
    return row


def validate_gui_acceptance(root):
    root=Path(root); work=root/'dev/jetmax/work'
    path=root/'dev/jetmax/evidence/s2/gui_approval.json'
    if not path.exists(): raise Rejected('USER_MODEL_GUI_ACCEPTANCE_REQUIRED')
    approval=json.loads(path.read_text())
    if not (approval.get('accepted') is True and approval.get('source')=='user'):
        raise Rejected('USER_MODEL_GUI_ACCEPTANCE_REQUIRED')
    if (approval.get('profile_sha256')!=file_sha256(work/'config/robot_profile.json') or
        approval.get('model_sha256')!=file_sha256(work/'models/jetmax_composite/robot_absolute.urdf')):
        raise Rejected('USER_MODEL_GUI_ACCEPTANCE_STALE')
    return approval
