import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'camera_eval_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.launch.py'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Guanyi520',
    maintainer_email='240497745@qq.com',
    description='ROS2 camera performance evaluation web system',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'aprilgrid_calibration_node = '
            'camera_eval_pkg.aprilgrid_calibration_node:main',
            'aprilgrid_image_id_tool = '
            'camera_eval_pkg.aprilgrid_image_id_tool:main',
            'aprilgrid_offline_calibration_node = '
            'camera_eval_pkg.aprilgrid_offline_calibration_node:main',
            'dynamic_range_eval_node = '
            'camera_eval_pkg.dynamic_range_eval_node:main',
            'snr_eval_node = camera_eval_pkg.snr_eval_node:main',
            'mtf50_eval_node = camera_eval_pkg.mtf50_eval_node:main',
            'sharpness_eval_node = '
            'camera_eval_pkg.sharpness_eval_node:main',
            'gray_levels_eval_node = '
            'camera_eval_pkg.gray_levels_eval_node:main',
            'brightness_eval_node = '
            'camera_eval_pkg.brightness_eval_node:main',
            'ir_fill_eval_node = camera_eval_pkg.ir_fill_eval_node:main',
            'response_time_eval_node = '
            'camera_eval_pkg.response_time_eval_node:main',
        ],
    },
)
