from cyberwave_ros2_utils.cyberwave_bridge import key_velocity


def test_held_keys_combine_and_expire():
    assert key_velocity({'move_forward': 10.0, 'turn_left': 10.2}, 10.3) == (1, 1)
    assert key_velocity({'move_backward': 10.0, 'turn_right': 10.2}, 10.3) == (-1, -1)
    assert key_velocity({'move_forward': 10.0}, 10.6) == (0, 0)
