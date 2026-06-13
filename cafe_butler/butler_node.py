#!/usr/bin/env python3
"""
Cafe Butler Robot - Main Node
Handles all 7 delivery scenarios using Nav2.
Author: Abhay
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from action_msgs.msg import GoalStatus
import threading
import time

LOCATIONS = {
    'home':    {'x':  0.0, 'y':  0.0},
    'kitchen': {'x':  2.0, 'y':  0.0},
    'table1':  {'x':  0.0, 'y':  2.0},
    'table2':  {'x': -2.0, 'y':  0.0},
    'table3':  {'x':  0.0, 'y': -2.0},
}

CONFIRMATION_TIMEOUT = 15.0


class ButlerRobot(Node):

    def __init__(self):
        super().__init__('butler_node')

        self._cb_group = ReentrantCallbackGroup()

        self._nav_client = ActionClient(
            self, NavigateToPose, 'navigate_to_pose',
            callback_group=self._cb_group)

        self._status_pub = self.create_publisher(String, '/butler/status', 10)

        self.create_subscription(
            String, '/butler/order', self._order_callback, 10,
            callback_group=self._cb_group)
        self.create_subscription(
            String, '/butler/confirm', self._confirm_callback, 10,
            callback_group=self._cb_group)
        self.create_subscription(
            String, '/butler/cancel', self._cancel_callback, 10,
            callback_group=self._cb_group)

        self._state           = 'IDLE'
        self._orders          = []
        self._current_table   = None
        self._confirmed       = False
        self._cancelled       = False
        self._cancel_target   = None
        self._cancelled_tables = set()        # tables cancelled, to be skipped later
        self._nav_event       = threading.Event()
        self._nav_success     = False
        self._goal_handle     = None
        self._goal_handle_lock = threading.Lock()

        self.get_logger().info('Butler Robot Ready!')
        self._publish_status('IDLE - Waiting for orders')

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _order_callback(self, msg):
        if self._state != 'IDLE':
            self.get_logger().warn('Robot busy! Order ignored.')
            return
        tables = [t.strip() for t in msg.data.split(',')]
        valid  = [t for t in tables if t in LOCATIONS]
        if not valid:
            self.get_logger().error(f'Invalid tables: {tables}')
            return
        self._orders        = valid
        self._cancelled     = False
        self._cancel_target = None
        self._cancelled_tables = set()
        self.get_logger().info(f'Order received for: {self._orders}')
        threading.Thread(target=self._run_delivery, daemon=True).start()

    def _confirm_callback(self, msg):
        self.get_logger().info('Confirmation received!')
        self._confirmed = True

    def _cancel_callback(self, msg):
        table = msg.data.strip()
        self.get_logger().info(f'Cancel received for: {table}')
        self._cancelled_tables.add(table)

        # Only abort the robot's CURRENT motion if the cancel applies to
        # what it is doing right now. Otherwise, just remember it for
        # the delivery loop to skip later (Milestone 7).
        affects_active_nav = (
            table == self._current_table
            or (len(self._orders) == 1 and table == self._orders[0]
                and self._current_table == 'kitchen')
        )

        if affects_active_nav:
            self._cancelled     = True
            self._cancel_target = table
            self._abort_current_goal()
        else:
            self.get_logger().info(f'Queued cancel for upcoming table: {table}')
            self._publish_status(f'Queued cancel for {table}')

    # ── Goal abort ────────────────────────────────────────────────────────────

    def _abort_current_goal(self):
        """Cancel the currently running Nav2 goal so the robot stops moving."""
        with self._goal_handle_lock:
            if self._goal_handle is not None:
                self.get_logger().info('Aborting active navigation goal...')
                cancel_future = self._goal_handle.cancel_goal_async()
                cancel_future.add_done_callback(self._on_goal_cancelled)

    def _on_goal_cancelled(self, future):
        self.get_logger().info('Navigation goal cancelled successfully.')
        self._nav_success = False
        self._nav_event.set()

    # ── Navigation ────────────────────────────────────────────────────────────

    def _navigate_to(self, location_name):
        if location_name not in LOCATIONS:
            return False

        loc = LOCATIONS[location_name]
        self._publish_status(f'Navigating to {location_name}')
        self.get_logger().info(f'Going to {location_name}...')

        if not self._nav_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Nav2 server not available!')
            return False

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp    = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = loc['x']
        goal.pose.pose.position.y = loc['y']
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.w = 1.0

        self._nav_event.clear()
        self._nav_success = False

        send_future = self._nav_client.send_goal_async(goal)
        send_future.add_done_callback(self._goal_response_cb)

        self._nav_event.wait(timeout=120.0)
        return self._nav_success

    def _goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected!')
            self._nav_event.set()
            return
        with self._goal_handle_lock:
            self._goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._nav_result_cb)

    def _nav_result_cb(self, future):
        with self._goal_handle_lock:
            self._goal_handle = None
        status = future.result().status
        self._nav_success = (status == GoalStatus.STATUS_SUCCEEDED)
        if self._nav_success:
            self.get_logger().info('Navigation succeeded!')
        else:
            self.get_logger().warn(f'Navigation failed/cancelled. Status: {status}')
        self._nav_event.set()

    # ── Confirmation wait ─────────────────────────────────────────────────────

    def _wait_for_confirmation(self, location):
        self._confirmed = False
        self._publish_status(f'Waiting for confirmation at {location}')
        self.get_logger().info(
            f'Waiting {CONFIRMATION_TIMEOUT}s for confirmation at {location}...')
        start = time.time()
        while time.time() - start < CONFIRMATION_TIMEOUT:
            if self._confirmed:
                return True
            if self._cancelled:
                return False
            time.sleep(0.3)
        self.get_logger().warn(f'Timeout at {location}!')
        return False

    # ── Main delivery logic ───────────────────────────────────────────────────

    def _run_delivery(self):
        orders = list(self._orders)
        self.get_logger().info(f'Starting delivery: {orders}')

        # ── Step 1: Go to kitchen ─────────────────────────────────────────────
        self._state = 'GOING_TO_KITCHEN'
        self._current_table = 'kitchen'

        if self._cancelled:
            self.get_logger().info('Cancelled before kitchen → going home')
            self._go_home()
            return

        reached_kitchen = self._navigate_to('kitchen')

        if self._cancelled and self._cancel_target not in orders:
            self.get_logger().info('Cancelled while going to kitchen → going home')
            self._go_home()
            return

        if not reached_kitchen and not self._cancelled:
            self.get_logger().warn('Cannot reach kitchen → going home')
            self._go_home()
            return

        if self._cancelled:
            self.get_logger().info('Cancel detected after kitchen nav → going home')
            self._go_home()
            return

        # ── Step 2: Wait at kitchen ───────────────────────────────────────────
        self._state = 'WAITING_KITCHEN'
        kitchen_ok = self._wait_for_confirmation('kitchen')

        if not kitchen_ok:
            self.get_logger().info('Kitchen not confirmed (timeout or cancel) → going home')
            self._go_home()
            return

        # ── Step 3: Deliver to each table ─────────────────────────────────────
        for i, table in enumerate(orders):

            # Milestone 7: skip any table cancelled at any point so far
            if table in self._cancelled_tables:
                self.get_logger().info(f'Skipping cancelled table: {table}')
                self._publish_status(f'Skipping {table} - cancelled')
                continue

            self._state         = 'GOING_TO_TABLE'
            self._current_table = table
            self._publish_status(f'Going to {table}')

            reached_table = self._navigate_to(table)

            # Milestone 4a: cancelled while going to THIS table
            if self._cancelled and self._cancel_target == table:
                self.get_logger().info(
                    f'Cancelled while going to {table} → kitchen → home')
                self._navigate_to('kitchen')
                self._go_home()
                return

            if not reached_table:
                self.get_logger().warn(f'Cannot reach {table} → skipping')
                continue

            # ── Wait at table ─────────────────────────────────────────────────
            self._state = 'WAITING_TABLE'
            confirmed   = self._wait_for_confirmation(table)

            if self._cancelled and self._cancel_target == table:
                self.get_logger().info(
                    f'Cancelled at {table} → kitchen → home')
                self._navigate_to('kitchen')
                self._go_home()
                return

            if confirmed:
                self.get_logger().info(f'Delivered to {table}!')
                self._publish_status(f'Delivered to {table}')
            else:
                is_last = (i == len(orders) - 1)
                if is_last and len(orders) == 1:
                    self.get_logger().info(
                        'Single order table timeout → kitchen → home')
                    self._navigate_to('kitchen')
                    self._go_home()
                    return
                self.get_logger().info(f'No confirm at {table} → moving on')

        # ── Step 4: After all tables ──────────────────────────────────────────
        if len(orders) > 1:
            self.get_logger().info('Multi-order done → kitchen → home')
            self._navigate_to('kitchen')

        self._go_home()

    def _go_home(self):
        self._state = 'RETURNING_HOME'
        self._publish_status('Returning home')
        self._navigate_to('home')
        self._state         = 'IDLE'
        self._orders        = []
        self._current_table = None
        self._confirmed     = False
        self._cancelled     = False
        self._cancel_target = None
        self._cancelled_tables = set()
        self._publish_status('IDLE - Ready for orders')
        self.get_logger().info('Back home! Ready.')

    def _publish_status(self, status):
        msg      = String()
        msg.data = f'[{self._state}] {status}'
        self._status_pub.publish(msg)
        self.get_logger().info(f'STATUS: {status}')


def main(args=None):
    rclpy.init(args=args)
    node     = ButlerRobot()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()