from setuptools import find_packages, setup
from glob import glob
setup(name='jetmax_sim_bridge',version='0.1.0',packages=find_packages(),
 data_files=[('share/ament_index/resource_index/packages',['resource/jetmax_sim_bridge']),
 ('share/jetmax_sim_bridge',['package.xml']),('share/jetmax_sim_bridge/launch',glob('launch/*.launch.py'))],
 install_requires=['setuptools'],zip_safe=True,maintainer='AstrEX',maintainer_email='maintainer@example.invalid',
 description='Bounded JetMax simulation adaptation of astrex.mm.v1',license='Apache-2.0',
 entry_points={'console_scripts':['jetmax_gateway = jetmax_sim_bridge.gateway:main']})
