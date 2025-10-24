#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
import threading


class OneDOFTestBench(Node):
    def __init__(self):
        super().__init__('one_dof_test_bench')
        self.get_logger().info('One DOF Test Bench started.')

        self.publisher_ = self.create_publisher(Float64, 'position_reference', 10)

        self.position_ref_deg = 0.0

        publish_rate_hz = 50.0
        self.timer = self.create_timer(1.0 / publish_rate_hz, self.timer_callback)

        # Background thread for keyboard input
        thread = threading.Thread(target=self.keyboard_input_loop, daemon=True)
        thread.start()


    def timer_callback(self):
        msg = Float64()
        msg.data = self.position_ref_deg
        self.publisher_.publish(msg)
        self.get_logger().info(f'Position reference: {msg.data} deg')

    def keyboard_input_loop(self):
        while rclpy.ok():
            try:
                user_input = input("Enter new position: ")
                self.position_ref_deg = float(user_input)
                # self.get_logger().info(f"Updated position reference to {self.position_ref_deg}")
            except ValueError:
                self.get_logger().warn("Invalid input. Please enter a valid number.")
            except (EOFError, KeyboardInterrupt):
                break

def main(args=None):
    rclpy.init(args=args)
    node = OneDOFTestBench()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
    
