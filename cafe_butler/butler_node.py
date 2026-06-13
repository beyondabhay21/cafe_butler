#!/usr/bin/env python3
"""
Cafe Butler Robot - Main Node
Handles all 7 delivery scenarios.
Author: Abhay
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from action_msgs.msg import GoalStatus
import threading
import time

# Named locations in Gazebo world
LOCATIONS = {
    'home':    {'x':  0.0,  'y':  0.0,  'yaw': 0.0},
    'kitchen': {'x':  2.5,  'y':  0.0,  'yaw': 0.0},
    'table1':  {'x':  0.0,  'y':  2.5,  'yaw': 0.0},
    'table2':  {'x': -2.5,  'y':  0.0,  'yaw': 0.0},
    'table3':  {'x':  0.0,  'y': -2.5,  'yaw': 0.0},
}

CONFIRMATION_TIMEOUT = 15.0  # seconds


class ButlerRobot(Node):
    """
    Butler robot state machine.
    States: IDLE -> GOING_TO_KITCHEN -> WAITING_KITCHEN ->
            GOING_TO_TABLE -> WAITING_TABLE -> RETURNING_HOME
    """

    def __init__(self):
        super().__init__('butler_node')

        # Nav2 action client
        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # Publishers and subscribers
        self._status_pub = self.create_publisher(String, '/butler/status', 10)
        self._order_sub = self.create_subscription(
            String, '/butler/order', self._order_callback, 10)
        self._confirm_sub = self.create_subscription(
            String, '/butler/confirm', self._confirm_callback, 10)
        self._cancel_sub = self.create_subscription(
            String, '/butler/cancel', self._cancel_callback, 10)

        # State variables
        self._state = 'IDLE'
        self._orders = []           # list of table names
        self._current_table = None
        self._confirmed = False
        self._cancelled = False
        self._cancel_target = None  # which table was cancelled

        self.get_logger().info('Butler Robot Ready! Waiting for orders...')
        self._publish_status('IDLE - Waiting for orders')

    # ── Callbacks ──────────────────────────────────────────────────────────

    def _order_callback(self, msg: String):
        """Receive order. Format: 'table1' or 'table1,table2,table3'"""
        if self._state != 'IDLE':
            self.get_logger().warn('Robot busy! Order ignored.')
            return

        tables = [t.strip() for t in msg.data.split(',')]
        valid = [t for t in tables if t in LOCATIONS]

        if not valid:
            self.get_logger().error(f'Invalid tables: {tables}')
            return

        self._orders = valid
        self._cancelled = False
        self._cancel_target = None
        self.get_logger().info(f'Order received for: {self._orders}')

        # Start delivery in a separate thread
        thread = threading.Thread(target=self._run_delivery, daemon=True)
        thread.start()

    def _confirm_callback(self, msg: String):
        """Receive confirmation from kitchen or table."""
        self.get_logger().info(f'Confirmation received: {msg.data}')
        self._confirmed = True

    def _cancel_callback(self, msg: String):
        """Cancel order for a specific table."""
        table = msg.data.strip()
        self.get_logger().info(f'Cancel received for: {table}')
        self._cancelled = True
        self._cancel_target = table

    # ── Navigation ─────────────────────────────────────────────────────────

    def _navigate_to(self, location_name: str) -> bool:
        """
        Navigate to a named location.
        Returns True if reached, False if failed or cancelled.
        """
        if location_name not in LOCATIONS:
            self.get_logger().error(f'Unknown location: {location_name}')
            return False

        loc = LOCATIONS[location_name]
        self._publish_status(f'Navigating to {location_name}')
        self.get_logger().info(f'Going to {location_name}...')

        # Wait for nav2
        if not self._nav_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Nav2 not available!')
            return False

        # Build goal
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = loc['x']
        goal.pose.pose.position.y = loc['y']
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.w = 1.0

        # Send goal
        future = self._nav_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected!')
            return False

        # Wait for result
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        status = result_future.result().status

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'Reached {location_name}!')
            return True
        else:
            self.get_logger().warn(f'Failed to reach {location_name}')
            return False

    def _wait_for_confirmation(self, location: str) -> bool:
        """
        Wait for confirmation at a location with timeout.
        Returns True if confirmed, False if timeout.
        """
        self._confirmed = False
        self._publish_status(f'Waiting for confirmation at {location}')
        self.get_logger().info(
            f'Waiting {CONFIRMATION_TIMEOUT}s for confirmation at {location}...')

        start = time.time()
        while time.time() - start < CONFIRMATION_TIMEOUT:
            if self._confirmed:
                self.get_logger().info('Confirmed!')
                return True
            time.sleep(0.5)

        self.get_logger().warn(f'Timeout waiting at {location}!')
        return False

    # ── Delivery State Machine ──────────────────────────────────────────────

    def _run_delivery(self):
        """
        Main delivery logic handling all 7 scenarios.
        This runs in a separate thread.
        """
        orders = list(self._orders)
        self.get_logger().info(f'Starting delivery for tables: {orders}')

        # ── Go to kitchen ──────────────────────────────────────────────────
        self._state = 'GOING_TO_KITCHEN'
        self._publish_status('Going to kitchen')

        # Scenario 4: cancelled while going to kitchen → go home
        if self._cancelled:
            self.get_logger().info('Cancelled while going to kitchen → going home')
            self._go_home()
            return

        reached_kitchen = self._navigate_to('kitchen')

        if not reached_kitchen:
            self.get_logger().warn('Could not reach kitchen → going home')
            self._go_home()
            return

        # ── Wait at kitchen ────────────────────────────────────────────────
        self._state = 'WAITING_KITCHEN'

        # Scenario 2 & 3a: wait for kitchen confirmation with timeout
        kitchen_confirmed = self._wait_for_confirmation('kitchen')

        if not kitchen_confirmed:
            # Scenario 3a: no confirmation at kitchen → go home
            self.get_logger().info('No kitchen confirmation → going home')
            self._go_home()
            return

        # ── Deliver to each table ──────────────────────────────────────────
        delivered_any = False

        for table in orders:

            # Scenario 7: order cancelled for this table → skip it
            if self._cancel_target == table:
                self.get_logger().info(f'Order cancelled for {table} → skipping')
                self._publish_status(f'Skipping {table} - cancelled')
                continue

            # Scenario 4: cancelled while going to table → go kitchen then home
            if self._cancelled and self._cancel_target != table:
                self.get_logger().info(
                    f'Cancelled while going to {table} → kitchen → home')
                self._navigate_to('kitchen')
                self._go_home()
                return

            # Go to table
            self._state = 'GOING_TO_TABLE'
            self._current_table = table
            self._publish_status(f'Going to {table}')

            reached_table = self._navigate_to(table)

            if not reached_table:
                self.get_logger().warn(f'Could not reach {table} → skipping')
                continue

            # ── Wait at table ──────────────────────────────────────────────
            self._state = 'WAITING_TABLE'

            # Scenario 2 & 6: wait for table confirmation with timeout
            table_confirmed = self._wait_for_confirmation(table)

            if table_confirmed:
                self.get_logger().info(f'Delivered to {table}!')
                self._publish_status(f'Delivered to {table}')
                delivered_any = True
            else:
                # Scenario 6: no confirmation at table → move to next table
                # Scenario 3b: if last table, go to kitchen first then home
                self.get_logger().info(
                    f'No confirmation at {table} → moving on')
                self._publish_status(f'No confirmation at {table} → next')

        # ── After all tables ───────────────────────────────────────────────
        # Scenarios 6 & 7: after final table go to kitchen before home
        if len(orders) > 1:
            self.get_logger().info('Multi-order complete → going to kitchen before home')
            self._navigate_to('kitchen')

        # Scenario 3b: if food received from kitchen but no table confirmation
        # already handled above in the loop

        self._go_home()

    def _go_home(self):
        """Return to home position and reset state."""
        self._state = 'RETURNING_HOME'
        self._publish_status('Returning home')
        self.get_logger().info('Returning to home position...')
        self._navigate_to('home')
        self._state = 'IDLE'
        self._orders = []
        self._current_table = None
        self._confirmed = False
        self._cancelled = False
        self._cancel_target = None
        self._publish_status('IDLE - Ready for orders')
        self.get_logger().info('Back home! Ready for next order.')

    def _publish_status(self, status: str):
        """Publish current status."""
        msg = String()
        msg.data = f'[{self._state}] {status}'
        self._status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ButlerRobot()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
