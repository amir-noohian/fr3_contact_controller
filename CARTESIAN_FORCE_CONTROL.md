# Cartesian force controller

`fr3_joint_controller/CartesianForceController` ports the force-only experiment
from `contact-control-franka`. Joints 2 and 4 regulate downward base-frame Z
force using the Pinocchio tool Jacobian. The other five joints hold the
angles captured at the end of taring. Force is feedforward plus bounded PI,
with integration enabled after contact confirmation and suspended during
active-joint saturation. The hardware backend supplies gravity compensation.

The plugin uses standard joint position, velocity and effort interfaces plus
the three force state interfaces of the configured sensor. A simulation
backend must supply those interfaces with the same stiffness-frame
robot-on-environment convention and handle gravity compensation.

## Configuration and loading

Build the package in the container:

```bash
cd /ros2_ws
source install/setup.bash
colcon build --symlink-install --packages-select fr3_joint_controller --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Restart Franka bringup from the sourced workspace. With the robot state
broadcaster running, inspect its full-state topic:

```bash
ros2 topic list -t | grep 'franka_msgs/msg/FrankaRobotState'
ros2 topic echo /franka_robot_state_broadcaster/robot_state --once --field f_t_ee.pose
ros2 topic echo /franka_robot_state_broadcaster/robot_state --once --field ee_t_k.pose
```

Use the topic listed by the first command if your bringup uses a namespace.
In `cartesian_force_controller.yaml`, fill both transform arrays in
`[x, y, z, qx, qy, qz, qw]` order. Copy `f_t_ee.pose` into
`flange_to_tool`, and `ee_t_k.pose` into `tool_to_stiffness`. These are
the robot's configured tool and stiffness transforms. Configuration fails
if either is missing. Update the transforms if the physical setup changes.
The workspace and Jacobian checks use the configured end-effector point.

Load the plugin inactive:

```bash
ros2 run controller_manager spawner cartesian_force_controller \
  --controller-manager /controller_manager \
  --param-file /ros2_ws/src/fr3_joint_controller/cartesian_force_controller.yaml \
  --inactive
ros2 control list_controllers
```

## Run behavior

Position the arm separately at the configured `contact_pose`, within 0.02 rad
on every joint, with the stationary tool clear of the surface. The surface
should be horizontal and below the tool, within the 10 mm contact search
travel. Deactivate any other arm effort controller before activating this
plugin. Activation starts a 250 ms unloaded tare followed automatically by
the experiment. There is no automatic move to the start pose or return home.

The reference ramps up, holds, then unloads using the configured timing.
Contact must be confirmed for 30 ms. The run checks force, travel, vertical
speed, joint excursion and available Z Jacobian authority. On completion or
a guard trip, effort slews to zero and the controller remains active in a
terminal state. Deactivate before the next run to release its effort interfaces.
Use the physical stop for unexpected motion.

```bash
ros2 control set_controller_state cartesian_force_controller active
ros2 control set_controller_state cartesian_force_controller inactive
```

## Record a run

Start the recorder before activation. Stop it after deactivation.

```bash
ros2 bag record /cartesian_force_controller/force_tracking
```

The topic is a `Float64MultiArray` published at approximately 50 Hz.
The fields in order are elapsed run time (s), force target (N), ramped
reference (N), measured compression (N), limited compression request (N),
tool X (m), tool Z (m), phase code, and seven outgoing joint efforts (Nm).

Phase codes are 0 taring, 1 seeking contact, 2 regulating, 3 complete,
4 invalid state or timing, 5 force limit, 6 workspace limit, 7 joint limit,
8 insufficient Jacobian authority, 9 no contact, 10 contact lost and
11 vertical speed limit.
