import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from pick_place_interfaces.action import PickAndPlace
from .kinematics import fk, ik


class PickAndPlaceServer(Node):
    def __init__(self):
        super().__init__('pick_and_place_server')
        self.declare_parameter('arm_joints', ['joint1', 'joint2', 'joint3', 'joint4'])
        self.declare_parameter('gripper_joint', 'gripper_joint')
        self.declare_parameter('gripper_open', 0.0)
        self.declare_parameter('gripper_closed', 0.5)
        self.declare_parameter('joint_min', [-math.pi / 2] * 4)
        self.declare_parameter('joint_max', [math.pi / 2] * 4)
        self.declare_parameter('tolerance_m', 0.005)
        self.arm_joints = self.get_parameter('arm_joints').value
        self.gripper_joint = self.get_parameter('gripper_joint').value
        self.open_angle = self.get_parameter('gripper_open').value
        self.closed_angle = self.get_parameter('gripper_closed').value
        self.lower = self.get_parameter('joint_min').value
        self.upper = self.get_parameter('joint_max').value
        self.tolerance = self.get_parameter('tolerance_m').value
        if (len(self.arm_joints) != 4 or len(set(self.arm_joints + [self.gripper_joint])) != 5
                or len(self.lower) != 4 or len(self.upper) != 4
                or any(lo >= hi for lo, hi in zip(self.lower, self.upper))
                or self.tolerance <= 0):
            raise ValueError('Check arm joint names, joint limits and tolerance')

        self.group = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.busy = False
        self.state = {}
        self.state_time = 0.0
        self.grip = self.open_angle
        self.publisher = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.subscription = self.create_subscription(
            JointState, '/joint_states', self.read_joints, 10,
            callback_group=self.group)
        self.server = ActionServer(
            self, PickAndPlace, '/pick_and_place',
            execute_callback=self.execute,
            goal_callback=self.accept_goal,
            cancel_callback=self.accept_cancel,
            callback_group=self.group)
        self.get_logger().info('Pick and place server ready')

    def read_joints(self, msg):
        # JointState order can differ from the controller order.
        with self.lock:
            if len(msg.name) != len(msg.position):
                return
            values = dict(zip(msg.name, msg.position))
            if all(n in values and math.isfinite(values[n]) for n in self.arm_joints):
                self.state = values
                self.state_time = time.monotonic()

    def current_joints(self, after=0.0):
        with self.lock:
            if self.state_time <= after or time.monotonic() - self.state_time > 1.0:
                return None
            return [self.state[n] for n in self.arm_joints]

    def accept_goal(self, _request):
        # Only one pick-and-place cycle at a time.
        with self.lock:
            if self.busy:
                return GoalResponse.REJECT
            self.busy = True
        return GoalResponse.ACCEPT

    def accept_cancel(self, _goal):
        return CancelResponse.ACCEPT

    def command(self, angles, grip, seconds=2):
        # Send only arm_joints to /arm_controller/joint_trajectory so the controller accepts the trajectory.
        msg = JointTrajectory()
        msg.joint_names = list(self.arm_joints)
        point = JointTrajectoryPoint()
        point.positions = [float(q) for q in angles]
        point.time_from_start.sec = seconds
        msg.points = [point]
        self.publisher.publish(msg)
        with self.lock:
            self.grip = grip

    def feedback(self, goal, status, distance=0):
        msg = PickAndPlace.Feedback()
        msg.status = status
        msg.distance = int(round(distance * 1000))  # metres to mm
        goal.publish_feedback(msg)

    def check_cancel(self, goal):
        if goal.is_cancel_requested:
            raise InterruptedError('Goal cancelled')
        if not rclpy.ok():
            raise RuntimeError('ROS is shutting down')

    def wait_for_state(self, goal):
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            self.check_cancel(goal)
            angles = self.current_joints()
            if angles is not None:
                return angles
            time.sleep(0.1)
        raise TimeoutError('No fresh /joint_states with the configured joint names')

    def move(self, goal, target, angles, grip, status):
        self.check_cancel(goal)
        start = time.monotonic()
        self.command(angles, grip)
        while time.monotonic() - start < 15.0:
            self.check_cancel(goal)
            actual = self.current_joints(after=start)
            if actual is not None:
                distance = math.dist(fk(actual), target)
                self.feedback(goal, status, distance)
                if distance <= self.tolerance:
                    return
            time.sleep(0.1)
        raise TimeoutError('Arm did not reach target; check joint states and controller')

    def move_gripper(self, goal, angles, grip, status):
        self.check_cancel(goal)
        self.command(angles, grip, seconds=1)
        # Allow time for the gripper to move (no grasp sensor required).
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            self.check_cancel(goal)
            self.feedback(goal, status)
            time.sleep(0.1)

    def hold(self):
        # Best-effort stop on cancellation or motion failure.
        angles = self.current_joints()
        if angles is not None and rclpy.ok():
            with self.lock:
                grip = self.state.get(self.gripper_joint, self.grip)
            if not math.isfinite(grip):
                grip = self.grip
            self.command(angles, grip, seconds=1)

    def execute(self, goal):
        result = PickAndPlace.Result()
        result.success = False
        motion_started = False
        try:
            pick = goal.request.pick_pose.position
            drop = goal.request.drop_pose.position
            pick_xyz = (pick.x, pick.y, pick.z)
            drop_xyz = (drop.x, drop.y, drop.z)
            # Check both targets before moving the robot.
            pick_angles = ik(*pick_xyz, self.lower, self.upper)
            drop_angles = ik(*drop_xyz, self.lower, self.upper)
            self.wait_for_state(goal)
            motion_started = True

            # Four phases of the assignment.
            self.move(goal, pick_xyz, pick_angles, self.open_angle, 0)
            self.move_gripper(goal, pick_angles, self.closed_angle, 1)
            self.move(goal, drop_xyz, drop_angles, self.closed_angle, 2)
            self.move_gripper(goal, drop_angles, self.open_angle, 3)

            self.check_cancel(goal)
            result.success = True
            goal.succeed()
        except InterruptedError:
            if motion_started:
                self.hold()
            goal.canceled()
        except Exception as error:
            self.get_logger().error(str(error))
            if motion_started:
                self.hold()
            if goal.is_cancel_requested:
                goal.canceled()
            else:
                goal.abort()
        finally:
            with self.lock:
                self.busy = False
        return result


def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlaceServer()
    # The joint-state subscriber must continue while an action is running.
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.server.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()