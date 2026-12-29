# Copyright 2021 Debby Nirwan
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from setuptools import setup

package_name = 'mapping_controller'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name, ['launch/mapping_controller_launch.py']),
        ('share/' + package_name + '/resource',
            ['resource/random_bounce.yaml']),
        ('share/' + package_name + '/resource',
            ['resource/configs.rviz']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    author='Debby Nirwan',
    author_email='debby_nirwan@yahoo.com',
    maintainer='Debby Nirwan',
    maintainer_email='debby_nirwan@yahoo.com',
    keywords=['ROS2', 'Webots', 'Probability Mapper',
              'Simulation', 'Examples'],
    classifiers=[
        'Intended Audience :: Developers',
        'Programming Language :: Python',
        'Topic :: Software Development',
    ],
    description='Mapping Controller for epuck on Webots Simulator',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'random_bounce = mapping_controller.random_bounce:main',
            'mission_controller = mapping_controller.mission_controller:main',
            'probability_mapper = mapping_controller.probability_mapper:main',
        ],
    },
)
