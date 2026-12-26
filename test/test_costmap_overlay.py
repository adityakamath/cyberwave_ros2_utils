import math

import numpy as np

from cyberwave_ros2_utils.costmap_overlay import ROBOT_RADIUS, floor_picture, png, robot_points


def slam():
    cells = np.zeros((40, 60), np.int16)   # 3 m x 2 m at 5 cm
    cells[0] = 100                          # a wall along the map's x axis
    return ('slam', cells, 0.05, (1.0, 2.0, math.pi / 2))


def at(picture, x, y):
    rgba, pixel, low_x, low_y = picture
    return tuple(rgba[rgba.shape[0] - 1 - int((y - low_y) / pixel), int((x - low_x) / pixel)])


def test_the_picture_is_aligned_with_the_environment():
    picture = floor_picture([slam()], None)
    rgba, pixel, low_x, low_y = picture
    assert math.isclose(low_x, -1.0) and math.isclose(low_y, 2.0)                  # the map is turned a quarter turn
    assert math.isclose(rgba.shape[1] * pixel, 2.0, abs_tol=pixel) and math.isclose(rgba.shape[0] * pixel, 3.0, abs_tol=pixel)
    assert at(picture, 0.98, 3.0) == (15, 15, 25, 255)                             # the wall runs along environment y
    assert at(picture, 0.0, 3.0) == (205, 230, 255, 255)


def test_costmap_and_robot_are_drawn_over_the_map():
    cost = np.zeros((40, 60), np.int16)
    cost[20, 30] = 100
    lethal = ('cost', cost, 0.05, slam()[3])
    picture = floor_picture([slam(), lethal], None)
    assert at(picture, 1.0 - 1.025, 2.0 + 1.525) == (255, 0, 200, 255)
    picture = floor_picture([slam()], (0.0, 3.0, 0.0))
    assert at(picture, 0.0, 3.1) == (0, 230, 60, 255)
    assert at(picture, 1.7 * ROBOT_RADIUS, 3.0) == (255, 230, 0, 255)


def test_the_picture_is_small():
    assert len(png(floor_picture([slam()], (0.0, 3.0, 0.0))[0])) < 2000


def test_the_robot_is_in_the_point_cloud_too():
    points = robot_points((1.0, 2.0, math.pi / 2), 0.1)
    disc = points[(points[:, 3] == 0.0) & (points[:, 4] == 230.0)]
    assert math.isclose(disc[:, 0].mean(), 1.0, abs_tol=0.02) and math.isclose(disc[:, 1].mean(), 2.0, abs_tol=0.02)


def test_the_live_picture_shows_only_costmaps_and_the_robot():
    cost = np.zeros((40, 60), np.int16)
    cost[20, 30] = 100
    picture = floor_picture([slam(), ('cost', cost, 0.05, slam()[3])], (0.0, 3.0, 0.0), paint_slam=False)
    assert at(picture, 0.0, 2.5)[3] == 0                                  # mapped free space stays clear
    assert at(picture, 0.98, 3.0)[3] == 0                                 # the map's own wall is not drawn
    assert at(picture, 1.0 - 1.025, 2.0 + 1.525) == (255, 0, 200, 255)    # an obstacle of the costmap is
    assert at(picture, 0.0, 3.1) == (0, 230, 60, 255)                     # and so is the robot
