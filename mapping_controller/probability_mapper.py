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
"""Build and publish a probability occupancy map from the laser scan readings."""

from array import array
from math import atan2, cos, degrees, erf, floor, log, sin, sqrt

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from sensor_msgs.msg import LaserScan
from tf2_ros import (Buffer, ConnectivityException, ExtrapolationException, LookupException,
                     StaticTransformBroadcaster, TransformListener)


ROBOT_DIAMETER = 0.07  # m
ROBOT_RADIUS = ROBOT_DIAMETER / 2.0
WORLD_WIDTH = 3  # m
WORLD_HEIGHT = 3  # m
RESOLUTION = 0.01  # 1 cm

WORLD_ORIGIN_X = - WORLD_WIDTH / 2.0
WORLD_ORIGIN_Y = - WORLD_HEIGHT / 2.0
MAP_WIDTH = round(WORLD_WIDTH / RESOLUTION)
MAP_HEIGHT = round(WORLD_HEIGHT / RESOLUTION)

# Limits of the probability of a cell. Without them the log odds of a cell that
# is observed over and over grow until they overflow.
MIN_PROB = 0.01
MAX_PROB = 0.99
INITIAL_PROBABILITY = 0.50
# Probability that a cell is occupied when a beam passes through it. It's closer
# to INITIAL_PROBABILITY than a hit is, because a beam that grazes an object also
# passes through some of its cells.
FREE_PROB = 0.35

# Distance measured by the sensor, and its standard deviation as a fraction of
# that distance: the lookup tables of the e-puck in Webots, see
# https://cyberbotics.com/doc/reference/distancesensor#lookup-table
INFRARED_READING = [
    0.000,
    0.005,
    0.010,
    0.015,
    0.020,
    0.030,
    0.040,
    0.050,
    0.060,
    0.070
]

INFRARED_STD_DEV = [
    0.000,
    0.003,
    0.007,
    0.0406,
    0.01472,
    0.0241,
    0.0287,
    0.04225,
    0.03065,
    0.04897
]

TOF_READING = [
    0.00,
    0.05,
    0.10,
    0.20,
    0.50,
    1.00,
    1.70,
    2.00
]

TOF_STD_DEV = [
    0.126,
    0.032,
    0.019,
    0.009,
    0.007,
    0.010,
    0.013,
    0.000
]


def log_odd(prob: float) -> float:
    return log(prob / (1.0 - prob))


def to_cell(x: float, y: float) -> tuple:
    """Convert a position in the map frame, in meter, to (column, row)."""
    return (floor((x - WORLD_ORIGIN_X) / RESOLUTION),
            floor((y - WORLD_ORIGIN_Y) / RESOLUTION))


def is_inside(cell_x: int, cell_y: int) -> bool:
    return 0 <= cell_x < MAP_WIDTH and 0 <= cell_y < MAP_HEIGHT


def bresenham_line(x0: int, x1: int, y0: int, y1: int):
    """Yield the cells from (x0, y0) to (x1, y1), including both."""
    # (https://en.wikipedia.org/wiki/Bresenham%27s_line_algorithm)
    dx = abs(x1 - x0)
    sx = 1 if x0 < x1 else -1
    dy = -abs(y1 - y0)
    sy = 1 if y0 < y1 else -1
    err = dx + dy
    while True:
        yield x0, y0
        if x0 == x1 and y0 == y1:
            break
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            x0 += sx
        if e2 <= dx:
            err += dx
            y0 += sy


def get_std_dev(reading: float, tof: bool) -> float:
    """Return the standard deviation, in meter, of a distance measured by a sensor."""
    if tof:
        return reading * float(np.interp(reading, TOF_READING, TOF_STD_DEV))
    return reading * float(np.interp(reading, INFRARED_READING, INFRARED_STD_DEV))


def get_hit_prob(reading: float, tof: bool) -> float:
    """
    Return the probability that the cell at the end of a beam is occupied.

    The object is somewhere around the reading, normally distributed. The more
    likely it's within the cell at the reading, the more the reading tells about
    that cell.
    """
    std_dev = get_std_dev(reading, tof)
    within_cell = 1.0
    if std_dev > 0.0:
        within_cell = erf(RESOLUTION / 2.0 / (std_dev * sqrt(2.0)))
    return INITIAL_PROBABILITY + (MAX_PROB - INITIAL_PROBABILITY) * within_cell


class ProbabilityMapper(Node):

    def __init__(self, name='probability_mapper'):
        super().__init__(name)

        fill_map_param = self.declare_parameter('fill_map', True)

        # Init map related elements, log odds indexed by [row, column]
        self._log_odds = np.full((MAP_HEIGHT, MAP_WIDTH), log_odd(INITIAL_PROBABILITY))
        self.map_publisher = self.create_publisher(
            OccupancyGrid,
            '/prob_map',
            qos_profile=QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST,
            )
        )
        self.tf_publisher = StaticTransformBroadcaster(self)
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = 'map'
        tf.child_frame_id = 'odom'
        tf.transform.translation.x = 0.0
        tf.transform.translation.y = 0.0
        tf.transform.translation.z = 0.0
        self.tf_publisher.sendTransform(tf)

        # Init laser related elements
        if fill_map_param.value:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.scanner_subscriber = self.create_subscription(LaserScan,
                                                               '/scan',
                                                               self.update_map,
                                                               1)

        # Publish initial map
        self.publish_map()

        # Publish map every second
        self.create_timer(1.0, self.publish_map)

    def publish_map(self):
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.info.resolution = RESOLUTION
        msg.info.width = MAP_WIDTH
        msg.info.height = MAP_HEIGHT
        msg.info.origin.position.x = WORLD_ORIGIN_X
        msg.info.origin.position.y = WORLD_ORIGIN_Y
        msg.data = array('b', self._to_percentage().tobytes())
        self.map_publisher.publish(msg)

    def _to_percentage(self) -> np.ndarray:
        """Return the probability of each cell, from 0 to 100."""
        prob = 1.0 / (1.0 + np.exp(-self._log_odds))
        return np.rint(prob * 100).astype(np.int8)

    def update_map(self, msg: LaserScan):
        # Determine transformation of laser and robot in respect to odometry
        try:
            tf = self.tf_buffer.lookup_transform('odom',
                                                 msg.header.frame_id,
                                                 msg.header.stamp)
        except (LookupException, ConnectivityException,
                ExtrapolationException):
            return
        q = tf.transform.rotation
        laser_rotation = atan2(2.0 * (q.w * q.z + q.x * q.y),
                               1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        robot_x = tf.transform.translation.x  # robot's center
        robot_y = tf.transform.translation.y  # robot's center

        # Fill the map based on known readings
        sensor_angle = msg.angle_min
        for laser_range in msg.ranges:
            if msg.range_min < laser_range < msg.range_max:
                angle = laser_rotation + sensor_angle
                # The ranges are from the robot's center, whereas the sensors
                # measure from its border
                prob = get_hit_prob(laser_range - ROBOT_RADIUS,
                                    tof=round(degrees(sensor_angle)) == 0)
                self._add_beam(to_cell(robot_x, robot_y),
                               to_cell(robot_x + laser_range * cos(angle),
                                       robot_y + laser_range * sin(angle)),
                               prob)
            sensor_angle += msg.angle_increment

        self._clear_footprint(*to_cell(robot_x, robot_y))

    def _add_beam(self, start: tuple, end: tuple, hit_prob: float):
        for cell in bresenham_line(start[0], end[0], start[1], end[1]):
            self._add_observation(cell, hit_prob if cell == end else FREE_PROB)

    def _add_observation(self, cell: tuple, prob: float):
        cell_x, cell_y = cell
        if not is_inside(cell_x, cell_y):
            return
        value = self._log_odds[cell_y, cell_x] + log_odd(prob) - log_odd(INITIAL_PROBABILITY)
        self._log_odds[cell_y, cell_x] = min(max(value, log_odd(MIN_PROB)), log_odd(MAX_PROB))

    def _clear_footprint(self, cell_x: int, cell_y: int):
        """Mark the cells under the robot as free."""
        radius = floor(ROBOT_RADIUS / RESOLUTION)
        rows = slice(max(cell_y - radius, 0), max(cell_y + radius + 1, 0))
        columns = slice(max(cell_x - radius, 0), max(cell_x + radius + 1, 0))
        self._log_odds[rows, columns] = log_odd(MIN_PROB)


def main(args=None):
    rclpy.init(args=args)
    epuck_mapper = ProbabilityMapper()
    try:
        rclpy.spin(epuck_mapper)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        epuck_mapper.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
