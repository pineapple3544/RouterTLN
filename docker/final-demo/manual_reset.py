"""Request fresh scan matching after the operator relocates the simulated car."""
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.executors import ExternalShutdownException
from std_srvs.srv import Trigger


# main 함수는 KN_Yeon 담당 (Git 이력 기준)
def main():
    rclpy.init()
    node = rclpy.create_node('manual_relocalization')
    client = node.create_client(Trigger, '/el/reset_memory')
    due = None
    pending = None

    # relocated 함수는 KN_Yeon 담당 (Git 이력 기준)
    def relocated(_):
        # The bridge applies the pose. Never decode, store or forward pose data.
        nonlocal due
        due = time.monotonic() + 0.25

    node.create_subscription(PoseWithCovarianceStamped, '/initialpose', relocated, 1, raw=True)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if pending is not None and pending.done():
                reply = pending.result()
                print(reply.message, flush=True)
                pending = None
            if due is not None and time.monotonic() >= due:
                due = None
                if pending is None and client.service_is_ready():
                    # Empty request. The controller independently checks that it is stopped.
                    pending = client.call_async(Trigger.Request())
                else:
                    print('Reset unavailable. Check the controller before repositioning.', flush=True)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
