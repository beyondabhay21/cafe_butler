#!/usr/bin/env python3
"""
Order Interface Node
Allows sending orders, confirmations and cancellations via CLI.
Author: Abhay
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import sys
import threading


class OrderInterface(Node):
    """Simple CLI interface for the butler robot."""

    def __init__(self):
        super().__init__('order_interface')

        self._order_pub = self.create_publisher(String, '/butler/order', 10)
        self._confirm_pub = self.create_publisher(String, '/butler/confirm', 10)
        self._cancel_pub = self.create_publisher(String, '/butler/cancel', 10)
        self._status_sub = self.create_subscription(
            String, '/butler/status', self._status_callback, 10)

        self.get_logger().info('Order Interface Ready!')
        self._print_help()

    def _status_callback(self, msg: String):
        print(f'\n[ROBOT STATUS] {msg.data}\n> ', end='', flush=True)

    def _print_help(self):
        print("""
╔══════════════════════════════════════════╗
║     CAFE BUTLER - ORDER INTERFACE        ║
╠══════════════════════════════════════════╣
║  order <table>          Single order     ║
║  order <t1>,<t2>,<t3>  Multiple orders  ║
║  confirm                Send confirm     ║
║  cancel <table>         Cancel table     ║
║  status                 Show help        ║
║  quit                   Exit             ║
╚══════════════════════════════════════════╝
Examples:
  order table1
  order table1,table2,table3
  confirm
  cancel table2
""")

    def run_cli(self):
        """Run interactive CLI."""
        while True:
            try:
                user_input = input('> ').strip().lower()

                if not user_input:
                    continue

                parts = user_input.split()
                cmd = parts[0]

                if cmd == 'quit':
                    break

                elif cmd == 'order' and len(parts) > 1:
                    msg = String()
                    msg.data = parts[1]
                    self._order_pub.publish(msg)
                    print(f'Order sent: {parts[1]}')

                elif cmd == 'confirm':
                    msg = String()
                    msg.data = 'confirmed'
                    self._confirm_pub.publish(msg)
                    print('Confirmation sent!')

                elif cmd == 'cancel' and len(parts) > 1:
                    msg = String()
                    msg.data = parts[1]
                    self._cancel_pub.publish(msg)
                    print(f'Cancel sent for: {parts[1]}')

                elif cmd == 'status':
                    self._print_help()

                else:
                    print('Unknown command. Type "status" for help.')

            except (KeyboardInterrupt, EOFError):
                break


def main(args=None):
    rclpy.init(args=args)
    node = OrderInterface()

    # Spin in background thread
    spin_thread = threading.Thread(
        target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    node.run_cli()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
