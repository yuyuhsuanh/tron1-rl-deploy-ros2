"""Run with a fresh MuJoCo launch in a dedicated ROS domain, without a physics process."""
import os
import time

import rclpy
from robot_interfaces.srv import SetMode


def main():
    if os.getenv('ROS_DOMAIN_ID') != '73' or os.getenv('ROS_LOCALHOST_ONLY') != '1':
        raise SystemExit('Use the dedicated local simulation domain (see README).')
    rclpy.init()
    node = rclpy.create_node('check_set_mode')
    client = node.create_client(SetMode, '/set_mode')
    assert client.wait_for_service(timeout_sec=10)

    def call(target, expected, success=True):
        future = client.call_async(SetMode.Request(mode=target))
        rclpy.spin_until_future_complete(node, future, timeout_sec=2)
        result = future.result()
        assert result and (result.current_mode, result.success) == (expected, success), result
        return result.message

    stand, balance, walk = SetMode.Request.STAND, SetMode.Request.BALANCE, SetMode.Request.WALK
    zero = SetMode.Request.ZERO_TORQUE
    call(balance, SetMode.Response.UNKNOWN, False)
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline:
        future = client.call_async(SetMode.Request(mode=stand))
        rclpy.spin_until_future_complete(node, future, timeout_sec=2)
        if future.result().success:
            break
    assert 'ramp' in call(balance, stand, False)
    time.sleep(1.3)
    call(walk, stand, False)
    call(255, stand, False)
    call(stand, stand)
    call(zero, zero)
    call(zero, zero)
    call(balance, zero, False)
    call(walk, zero, False)
    call(stand, stand)
    assert 'ramp' in call(balance, stand, False)
    call(zero, zero)
    call(stand, stand)
    time.sleep(1.3)
    call(balance, balance)
    call(zero, zero)
    call(balance, zero, False)
    call(stand, stand)
    time.sleep(1.3)
    call(balance, balance)
    call(walk, balance, False)
    call(stand, stand)
    call(balance, balance)
    time.sleep(3)
    call(balance, balance)
    time.sleep(2.6)
    call(walk, walk)
    call(walk, walk)
    call(stand, walk, False)
    call(balance, balance)
    call(walk, balance, False)
    time.sleep(5.6)
    call(walk, walk)
    call(zero, zero)
    call(walk, zero, False)
    call(stand, stand)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
