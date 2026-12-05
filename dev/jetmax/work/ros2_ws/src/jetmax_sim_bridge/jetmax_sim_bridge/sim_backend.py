"""Select an isolated local ROS domain without importing a physics engine."""

import os

DOMAINS = {'isaac': '71', 'gazebo': '72', 'mujoco': '74'}


def backend_name():
    name = os.environ.get('JETMAX_SIM_BACKEND', 'isaac')
    if name not in DOMAINS:
        raise ValueError(f'Unknown JetMax simulation backend {name!r}')
    return name


def check_domain():
    name = backend_name()
    if os.environ.get('ROS_DOMAIN_ID') != DOMAINS[name]:
        raise ValueError(f'{name} requires ROS_DOMAIN_ID={DOMAINS[name]}')
    if os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        raise ValueError('JetMax simulation requires LOCALHOST discovery')
    return name


if __name__ == '__main__':
    print(DOMAINS[backend_name()])
