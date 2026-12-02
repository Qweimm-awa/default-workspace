from glob import glob
from pathlib import Path

from setuptools import setup

package = 'air_ground_sim'
warehouse_2_files = {}
for file in sorted(Path('maps/warehouse_2').rglob('*')):
    if file.is_file():
        warehouse_2_files.setdefault(str(Path('share') / package / file.parent), []).append(str(file))

setup(
    name=package,
    version='0.1.0',
    packages=[package],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml']),
        ('share/' + package + '/launch', glob('launch/*.launch.py')),
        ('share/' + package + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package + '/maps/warehouse', glob('maps/warehouse/*')),
        *warehouse_2_files.items(),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': [
        'tof = air_ground_sim.nodes:tof_main',
        'lora = air_ground_sim.nodes:lora_main',
        'ground = air_ground_sim.nodes:ground_main',
        'air = air_ground_sim.nodes:air_main',
        'check_demo = air_ground_sim.check_demo:main',
    ]},
)
