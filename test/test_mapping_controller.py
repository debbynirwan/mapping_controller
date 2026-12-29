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
"""Unit tests of the probability mapper and of the saved maps."""

from math import cos, pi, radians, sin

import cv2
from geometry_msgs.msg import TransformStamped
from mapping_controller import mission_controller, probability_mapper
from mapping_controller.mission_controller import MissionController
from mapping_controller.probability_mapper import ProbabilityMapper, ROBOT_RADIUS
from nav_msgs.msg import OccupancyGrid
import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import LaserScan
from tf2_ros import ExtrapolationException

UNKNOWN = 50


class FakeTfBuffer:

    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.available = True

    def lookup_transform(self, _target, _source, _time):
        if not self.available:
            raise ExtrapolationException
        tf = TransformStamped()
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.z = sin(self.yaw / 2)
        tf.transform.rotation.w = cos(self.yaw / 2)
        return tf


@pytest.fixture(autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def mapper():
    node = ProbabilityMapper()
    node.tf_buffer = FakeTfBuffer()
    yield node
    node.destroy_node()


def scan(distance: float, angle: float = 0.0) -> LaserScan:
    """Return a scan with one reading, the distance is from the robot's center."""
    return LaserScan(angle_min=angle, angle_increment=radians(15),
                     range_min=0.044, range_max=1.035, ranges=[distance])


def published(mapper: ProbabilityMapper) -> np.ndarray:
    messages = []
    mapper.map_publisher.publish = messages.append
    mapper.publish_map()
    info = messages[0].info
    return np.array(messages[0].data).reshape(info.height, info.width)


def occupied(mapper: ProbabilityMapper) -> list:
    return [(int(x), int(y)) for y, x in np.argwhere(published(mapper) > UNKNOWN)]


@pytest.mark.parametrize('x, y, cell', [(-1.5, -1.5, (0, 0)),
                                        (0.005, 0.005, (150, 150)),
                                        (-0.005, -0.005, (149, 149)),
                                        (1.495, 0.505, (299, 200))])
def test_to_cell(x, y, cell):
    assert probability_mapper.to_cell(x, y) == cell


def test_initial_map_is_unknown(mapper):
    assert np.all(published(mapper) == UNKNOWN)


@pytest.mark.parametrize('yaw, cell', [(0.0, (200, 150)), (pi / 2, (150, 200)),
                                       (pi, (99, 150)), (-pi / 2, (150, 99))])
def test_object_is_mapped_where_it_is(mapper, yaw, cell):
    mapper.tf_buffer.x = mapper.tf_buffer.y = 0.005
    mapper.tf_buffer.yaw = yaw
    mapper.update_map(scan(0.5 if yaw in (0.0, pi / 2) else 0.51))
    assert occupied(mapper) == [cell]


def test_beam_frees_the_cells_it_passes(mapper):
    mapper.update_map(scan(0.505))
    grid = published(mapper)
    assert np.all(grid[150, 150:200] < UNKNOWN)
    assert np.all(grid[150, 201:] == UNKNOWN)


def test_object_stays_when_seen_many_times(mapper):
    for _ in range(1000):
        mapper.update_map(scan(0.505))
    assert published(mapper)[150, 200] == 99


def test_removed_object_is_eventually_freed(mapper):
    for _ in range(1000):
        mapper.update_map(scan(0.505))
    for _ in range(20):
        mapper.update_map(scan(0.805))
    assert published(mapper)[150, 200] < 10


@pytest.mark.parametrize('x, y, yaw', [(1.3, 0.0, 0.0), (-1.3, 0.0, pi),
                                       (0.0, 1.3, pi / 2), (0.0, -1.3, -pi / 2)])
def test_reading_outside_of_the_map_does_not_wrap_around(mapper, x, y, yaw):
    mapper.tf_buffer.x, mapper.tf_buffer.y, mapper.tf_buffer.yaw = x, y, yaw
    mapper.update_map(scan(0.5))
    grid = published(mapper)
    assert not np.any(grid > UNKNOWN)
    column, row = probability_mapper.to_cell(x, y)
    assert grid[row, column] < UNKNOWN
    assert np.all(np.roll(grid, 150, axis=(0, 1))[row, column] == UNKNOWN)


@pytest.mark.parametrize('x, y', [(1.485, 1.485), (-1.485, -1.485), (5.0, 5.0), (-5.0, -5.0)])
def test_footprint_at_the_border(mapper, x, y):
    mapper.tf_buffer.x, mapper.tf_buffer.y = x, y
    mapper.update_map(scan(0.0))
    freed = np.count_nonzero(published(mapper) < UNKNOWN)
    assert freed == (25 if abs(x) < 1.5 else 0)


def test_std_dev_is_in_meter():
    # The noise of the lookup table is a fraction of the reading
    assert probability_mapper.get_std_dev(0.5, tof=True) == pytest.approx(0.0035)
    assert probability_mapper.get_std_dev(0.04, tof=False) == pytest.approx(0.001148)


def test_noisier_reading_is_weaker_evidence():
    near = probability_mapper.get_hit_prob(0.2, tof=True)
    far = probability_mapper.get_hit_prob(1.0, tof=True)
    assert 0.5 < far < near <= 0.99


@pytest.mark.parametrize('reading', [0.0, 0.009, 1.0, 2.0, 3.0])
def test_hit_prob_is_always_valid(reading):
    for tof in (True, False):
        assert 0.5 < probability_mapper.get_hit_prob(reading, tof) <= 0.99


def test_reading_is_measured_from_the_border_of_the_robot(mapper):
    mapper.update_map(scan(0.505))
    expected = probability_mapper.get_hit_prob(0.505 - ROBOT_RADIUS, tof=True)
    assert published(mapper)[150, 200] == round(expected * 100)


def test_scan_without_transform_is_ignored(mapper):
    mapper.tf_buffer.available = False
    mapper.update_map(scan(0.505))
    assert np.all(published(mapper) == UNKNOWN)


def grid_message(rows: list) -> OccupancyGrid:
    msg = OccupancyGrid()
    msg.info.height = len(rows)
    msg.info.width = len(rows[0])
    msg.data = [cell for row in rows for cell in row]
    return msg


def test_images_have_the_top_of_the_map_in_the_first_row():
    # the last row of an occupancy grid is the top
    simple = grid_message([[-1, 0, 100], [0, 0, 0]])
    assert mission_controller.to_map_image(simple).tolist() == [[255, 255, 255],
                                                                [128, 255, 0]]
    prob = grid_message([[50, 90, 100], [0, 0, 0]])
    assert mission_controller.to_prob_image(prob).tolist() == [[255, 255, 255],
                                                               [127, 25, 0]]
    assert mission_controller.to_max_likelihood_image(prob).tolist() == [[255, 255, 255],
                                                                         [127, 0, 0]]


@pytest.fixture
def controller(monkeypatch, tmp_path):
    monkeypatch.setattr('rclpy.client.Client.wait_for_service', lambda *_, **__: True)
    monkeypatch.setattr('rclpy.client.Client.call_async', lambda *_, **__: None)

    def create(path=tmp_path, mapping_time='3'):
        rclpy.shutdown()
        rclpy.init(args=['--ros-args', '-p', 'use_probability:=true', '-p', 'mapper:=true',
                         '-p', f'path:={path}', '-p', f'mapping_time:={mapping_time}'])
        return MissionController()

    return create


@pytest.mark.parametrize('mapping_time, seconds', [('3', 180), ('0.5', 30)])
def test_mapping_time(controller, mapping_time, seconds):
    node = controller(mapping_time=mapping_time)
    assert node.timer.timer_period_ns == seconds * 1e9
    node.destroy_node()


def test_maps_are_saved(controller, tmp_path):
    node = controller()
    node.occupancy_grid_callback(grid_message([[-1, 0, 100], [0, 0, 0]]))
    node.occupancy_prob_grid_callback(grid_message([[50, 90, 100], [0, 0, 0]]))
    node.timer_callback()
    for name in ('map.png', 'prob_map.png', 'prob_map_max_likelihood.png'):
        image = cv2.imread(str(tmp_path / name), cv2.IMREAD_UNCHANGED)
        assert image.shape == (2, 3)
        assert image[0].tolist() == [255, 255, 255]
    node.destroy_node()


def test_missing_map_or_directory_does_not_crash(controller, tmp_path):
    node = controller(path=tmp_path / 'missing')
    node.occupancy_grid_callback(grid_message([[0]]))
    node.timer_callback()
    assert list(tmp_path.iterdir()) == []
    node.destroy_node()
