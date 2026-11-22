"""Query the R1's current FSM id over ROS 2.

Run after sourcing unitree_ros2/setup.sh:
    python3 test.py            (or: ros2 run manipulation loco_test)
"""
import threading

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from manipulation.loco_client import LocoClient

def main():
    rclpy.init()
    node = Node('loco_test')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    client = LocoClient(node, timeout=10.0)
    try:
        code, fsm_id = client.GetFsmId()
        print(f'GetFsmId -> code: {code}, current fsm_id: {fsm_id}')

        if fsm_id == 0:
            print("Switching to Standing Mode")
            client.Stance()
        elif fsm_id == 4:
            print("Switching to Zero Torque Mode")
            client.ZeroTorque()
    finally:
        executor.shutdown()
        spin_thread.join()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
