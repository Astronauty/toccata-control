#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
import struct

try:
    import can
except ImportError:
    raise ImportError("python-can not found. Make sure it's installed in your Conda environment.")

class CANPositionSender(Node):
    def __init__(self):
        super().__init__('can_position_sender_conda')

        # ROS subscriber
        self.subscription = self.create_subscription(
            Float64,
            'position_ref',
            self.listener_callback,
            10
        )

        # CAN setup
        try:
            self.bus = can.interface.Bus(channel='can0', bustype='socketcan')
            self.get_logger().info("Connected to CAN interface can0")
        except Exception as e:
            self.get_logger().error(f"Failed to connect to CAN: {e}")
            self.bus = None

        # Example CAN ID
        self.can_id = 0x100

    def listener_callback(self, msg: Float64):
        position = msg.data
        self.get_logger().info(f"Received position ref: {position:.3f}")

        if self.bus is None:
            return

        # Convert float to 4 bytes
        data = struct.pack('<f', position)

        can_msg = can.Message(arbitration_id=self.can_id, data=data, is_extended_id=False)

        try:
            self.bus.send(can_msg)
            self.get_logger().info(f"Sent CAN msg ID=0x{self.can_id:X}, data={data.hex()}")
        except can.CanError as e:
            self.get_logger().error(f"CAN send failed: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = CANPositionSender()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
