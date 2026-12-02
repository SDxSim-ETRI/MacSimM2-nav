from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'husky_piper_mujoco'

# Recursively collect all files in entity/ directory
def get_entity_data_files():
    data_files = []
    for root, dirs, files in os.walk('entity', followlinks=True):
        # skip git metadata (the small-house arena is a git submodule)
        dirs[:] = [d for d in dirs if d != '.git']
        files = [f for f in files if f not in ('.git', '.gitignore', '.gitmodules')]
        if files:
            # Convert entity/arenas/... to share/husky_piper_mujoco/entity/arenas/...
            install_dir = os.path.join('share', package_name, root)
            file_list = [os.path.join(root, f) for f in files]
            data_files.append((install_dir, file_list))
    return data_files

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')
            + glob('config/*.rviz')),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
        # Install scripts to lib/package_name for executable node
        ('lib/' + package_name, glob('scripts/*.py')),
    ] + get_entity_data_files(),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='greatk-gndr',
    maintainer_email='sholee44@gmail.com',
    description='MuJoCo simulation of Husky A300 + AgileX Piper with ros2_control, teleop, SLAM and Nav2 (small-house world)',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        ],
    },
)
