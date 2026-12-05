# Lab 3 - Autonomous Pick and Place

A simple ROS 2 Python solution. It reuses the Gazebo arm and serial bridge from Lab 2.

## 1. Files

- `src/pick_place_interfaces/action/PickAndPlace.action`: goal, result and feedback.
- `src/pick_place_control/pick_place_control/kinematics.py`: FK and IK.
- `src/pick_place_control/pick_place_control/pick_and_place_server.py`: action server.
- `test_kinematics.py`: standalone mathematical tests (no ROS required).

## 2. Build

Extract the ZIP and open a terminal inside `lab3_solution`. Source your ROS 2 installation (Jazzy example below; change `jazzy` if needed). If Lab 2 is in another workspace, source its install/setup.bash too.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Alternatively, copy the two folders inside `src` into your existing ROS 2 workspace's `src` folder and build there.

## 3. Match the Lab 2 arm (important)

Start Lab 2 Gazebo and the trajectory controller using your existing launch command. Check:

```bash
ros2 topic echo /joint_states --once
ros2 topic info /arm_controller/joint_trajectory
ros2 control list_controllers
```

The default names are `joint1`, `joint2`, `joint3`, `joint4`, `gripper_joint`. Change them to your actual URDF/controller joint names. The server assumes the same trajectory controller accepts all five joints. If your gripper has its own controller, adapt `command()` to publish a separate gripper trajectory on the real gripper controller topic. If Lab 2's controller uses a different interface, adapt the publisher accordingly.

The default gripper positions (0.0 open and 0.5 closed radians) and arm joint limits (-pi to pi) are placeholders, not measured hardware limits. Set real joint limits and gripper positions from your URDF and servo calibration. Check directions and zero offsets: the kinematics assume base yaw, then three pitch joints, positive pitch raises the arm from horizontal. Adjust angle conversion if Lab 2 uses different axes or home positions. Goal z is measured from the working plane. If your URDF uses another origin, convert coordinates accordingly.

## 4. Run the server

```bash
ros2 run pick_place_control pick_and_place_server
```

Example overriding the defaults (replace example values with actual Lab 2 values):

```bash
ros2 run pick_place_control pick_and_place_server --ros-args \
  -p arm_joints:="[joint1, joint2, joint3, joint4]" \
  -p gripper_joint:=gripper_joint \
  -p gripper_open:=0.0 -p gripper_closed:=0.5 \
  -p joint_min:="[-3.14, -3.14, -3.14, -3.14]" \
  -p joint_max:="[3.14, 3.14, 3.14, 3.14]"
```

## 5. Send the goal

In another terminal, source ROS 2 and the built workspace, then run the example from the assignment:

```bash
ros2 action send_goal /pick_and_place pick_place_interfaces/action/PickAndPlace \
  "{pick_pose: {position: {x: 0.1, y: 0.0, z: 0.2}, orientation: {w: 1.0}}, drop_pose: {position: {x: 0.2, y: 0.1, z: 0.05}, orientation: {w: 1.0}}}" \
  --feedback
```

Expected sequence:

| Status | Meaning | Distance |
| --- | --- | --- |
| 0 | Moving to pick pose | Current FK distance in mm |
| 1 | Closing gripper | 0 |
| 2 | Moving to drop pose | Current FK distance in mm |
| 3 | Opening gripper | 0 |

Expected result after all phases finish: `success: true`. Arrival tolerance is 5 mm. Missing joint feedback, unreachable goals and motion timeouts cause failure. Cancellation requests a best-effort hold, not an emergency stop.

## 6. How the math works

The drawing gives base height = 0.071 m, L1 = 0.100 m, L2 = 0.128 m, L3 = 0.070 m, gripper = 0.110 m. The gripper is assumed aligned with L3, so the last rigid segment is 0.180 m.

- FK adds each link's horizontal and vertical projection, then uses base yaw to compute x and y.
- IK selects a tool pitch, removes the last segment to find the wrist centre, and solves the remaining two-link triangle using the cosine rule. Both elbow branches are tried. Because orientation is optional, several candidate tool pitches are tried until a valid solution is found. Exact singularities are rejected. The search is discrete, so it is not an exhaustive workspace solver.
- The server reads actual joint positions from `/joint_states` and computes the distance with FK, rather than assuming the arm has arrived after a fixed delay.
- The gripper uses a two-second wait; there is no sensor verification that it actually grasped an object.

## 7. Test and demonstrate

Run `python3 test_kinematics.py` to test the math without ROS. Then test in Gazebo first, verify the arm's FK matches the URDF, confirm trajectories stay within limits and avoid collisions. Only after calibration, reconnect your Lab 2 serial bridge or equivalent existing micro-ROS adapter for the real servos. This solution outputs JointTrajectory, not a raw servo array. If your low-level node receives an array directly, keep/use the adapter that translates trajectory angles to its array format.

No collision planning or MoveIt 2 is included. The supplied PDF does not contain the URDF, controller config, bridge or calibration. The actual Gazebo/hardware demo must be performed using your Lab 2 setup; no real ROS installation was available in the file-creation environment.
# lap3_design
