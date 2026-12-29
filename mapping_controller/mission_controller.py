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
"""Command the robot to bounce, and save the maps when the mapping time is over."""

import os
from pathlib import Path

import cv2
from nav_msgs.msg import OccupancyGrid
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import SetBool

UNOBSERVED = -1
UNOCCUPIED = 0
MINUTE = 60
DEFAULT_MAPPING_TIME = 5
MAX_CONFIDENCE = 100.0
MIN_LIKELIHOOD_THRES = 50
PNG_OCCUPIED = 0
PNG_UNOCCUPIED = 255
PNG_UNOBSERVED = 128


def grid_to_rows(msg: OccupancyGrid) -> np.ndarray:
    """
    Return the cells of an occupancy grid as image rows.

    The first row of an occupancy grid is the bottom of the map (min y), whereas
    the first row of an image is the top (max y).
    """
    grid = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
    return np.flipud(grid)


def to_prob_image(msg: OccupancyGrid) -> np.ndarray:
    """Return an image that is darker where the cell is more likely occupied."""
    return ((MAX_CONFIDENCE - grid_to_rows(msg)) / MAX_CONFIDENCE
            * PNG_UNOCCUPIED).astype(np.uint8)


def to_max_likelihood_image(msg: OccupancyGrid) -> np.ndarray:
    """Return the probability image, with the cells likely occupied in black."""
    image = to_prob_image(msg)
    image[image < MIN_LIKELIHOOD_THRES] = PNG_OCCUPIED
    return image


def to_map_image(msg: OccupancyGrid) -> np.ndarray:
    """Return an image of a map that only has unobserved, free, and occupied cells."""
    rows = grid_to_rows(msg)
    image = np.full(rows.shape, PNG_OCCUPIED, dtype=np.uint8)
    image[rows == UNOBSERVED] = PNG_UNOBSERVED
    image[rows == UNOCCUPIED] = PNG_UNOCCUPIED
    return image


class MissionController(Node):

    def __init__(self):
        super().__init__('mission_controller')

        self._start_bouncing_srv = self.create_client(SetBool,
                                                      '/start_stop_bouncing')
        self._use_probability = self.declare_parameter('use_probability',
                                                       False)
        self._use_mapper = self.declare_parameter('mapper', False)
        # dynamic typing: accept both "3" and "0.5"
        self._mapping_time = self.declare_parameter(
            'mapping_time', DEFAULT_MAPPING_TIME,
            ParameterDescriptor(description='Mapping time in minutes',
                                dynamic_typing=True))
        self._path = self.declare_parameter('path', str(Path.home()))
        self._bounce = True
        self._map = None
        self._prob_map = None

        if self._use_probability.value:
            self.create_subscription(OccupancyGrid, '/prob_map',
                                     self.occupancy_prob_grid_callback, 1)
        if self._use_mapper.value:
            self.create_subscription(OccupancyGrid, '/map',
                                     self.occupancy_grid_callback, 1)
        self.timer = self.create_timer(float(self._mapping_time.value) * MINUTE,
                                       self.timer_callback)

        while not self._start_bouncing_srv.wait_for_service(timeout_sec=1.0):
            if not rclpy.ok():
                return
            self.get_logger().info('service not available, waiting again...')
        self._toggle_bouncing()

    def _toggle_bouncing(self):
        request = SetBool.Request()
        request.data = self._bounce
        self._bounce = not self._bounce
        self._start_bouncing_srv.call_async(request)

    def timer_callback(self):
        self.timer.cancel()
        self._toggle_bouncing()

        if self._use_probability.value:
            self._save('prob_map.png', self._prob_map, to_prob_image)
            self._save('prob_map_max_likelihood.png', self._prob_map,
                       to_max_likelihood_image)
        if self._use_mapper.value:
            self._save('map.png', self._map, to_map_image)

        self.get_logger().info('mapping completed')

    def _save(self, file_name: str, grid: OccupancyGrid, to_image):
        if grid is None:
            self.get_logger().error(f'{file_name} not saved, no map was received')
            return
        file_path = os.path.join(self._path.value, file_name)
        # imwrite returns False when it can't write, e.g. to a missing directory
        if cv2.imwrite(file_path, to_image(grid)):
            self.get_logger().info(f'saved {file_path}')
        else:
            self.get_logger().error(f'failed to save {file_path}')

    def occupancy_grid_callback(self, msg):
        self._map = msg

    def occupancy_prob_grid_callback(self, msg):
        self._prob_map = msg


def main(args=None):
    rclpy.init(args=args)
    mission_controller = MissionController()
    try:
        rclpy.spin(mission_controller)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        mission_controller.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
