# Cartesian force controller

`fr3_contact_controller/CartesianForceController` ports the force-only experiment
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
colcon build --symlink-install --packages-select fr3_contact_controller --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Restart Franka bringup from the sourced workspace. On the FR3, keep the
Franka robot state broadcaster running. The controller reads the current
flange-to-end-effector transform (`f_t_ee`) and end-effector-to-stiffness
transform (`ee_t_k`) from its full-state topic and copies them on activation.
The first defines the tool point for kinematics. The second gives the
orientation of the frame used for estimated force feedback.

The default topic is `/franka_robot_state_broadcaster/robot_state`. To verify
the topic or inspect the published transforms:

```bash
ros2 topic list -t | grep 'franka_msgs/msg/FrankaRobotState'
ros2 topic echo /franka_robot_state_broadcaster/robot_state --once --field f_t_ee.pose
ros2 topic echo /franka_robot_state_broadcaster/robot_state --once --field ee_t_k.pose
```

Set `robot_state_topic` in `cartesian_force_controller.yaml` if your
broadcaster uses a different topic. Activation requires a valid sample
received within the last second. For a backend without a Franka state
broadcaster, set both `flange_to_tool` and `tool_to_stiffness` explicitly
in `[x, y, z, qx, qy, qz, qw]` order.

Load the plugin inactive:

```bash
ros2 run controller_manager spawner cartesian_force_controller \
  --controller-manager /controller_manager \
  --param-file /ros2_ws/src/fr3_contact_controller/cartesian_force_controller.yaml \
  --inactive
ros2 control list_controllers
```

## Run behavior

Position the arm manually with the stationary tool clear of the surface.
The controller captures the current joint angles on activation.
Set `require_contact_pose: true` to require the configured `contact_pose`
within 0.02 rad on every joint. The surface
should be horizontal and below the tool, within the 10 mm contact search
travel. Deactivate any other arm command controller before activating this
plugin.

Activation runs two phases:

1. **Tare.** Hold the captured joint angles and collect 250 ms of continuous
   stationary, unloaded force samples. Motion restarts the sample window.
   The controller stops if the tare is incomplete after two seconds.
2. **Force control.** Ramp the downward force reference from the corrected
   measurement to the configured target, hold, and unload toward zero.
   The reference is applied through the tool's Z Jacobian. The integral
   term is enabled after 30 ms of confirmed contact. The controller stops
   if contact isn't confirmed within four seconds or 10 mm of vertical
   travel.

Set the target with `force_target` in the YAML. The measured-force abort
threshold is `max_measured_force`. Commanded compression is capped at
10 N, and the configured vertical speed abort
threshold is 0.5 m/s. The controller also checks workspace travel, joint
excursion, and available Z Jacobian
authority. On completion or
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
cd /ros2_ws/src/fr3_contact_controller
mkdir -p data/cartesian_force_controller
ros2 bag record -o data/cartesian_force_controller/force_tracking_run \
  /cartesian_force_controller/force_tracking /joint_states
```

The topic is a `Float64MultiArray` published at approximately 50 Hz.
The fields in order are elapsed run time (s), force target (N), ramped
reference (N), measured compression (N), limited compression request (N),
tool X (m), tool Z (m), phase code, seven outgoing joint efforts (Nm),
vertical velocity (m/s), and the configured speed guard (m/s).

Phase codes are 0 taring, 2 force control, 3 complete,
4 invalid state or timing, 5 force limit, 6 workspace limit, 7 joint limit,
8 insufficient Jacobian authority, 9 no contact, 10 contact lost,
11 vertical speed limit, and 14 tare timed out. Older bags can also contain
1 seeking contact, 12 settling, and 13 settling timed out.

Run the plotter on the host with the same Python environment used for
`plot_joint_controller.py`:

```bash
python scripts/plot_cartesian_force_controller.py data/cartesian_force_controller/force_tracking_run
```

The plot shows the ramped reference and tared measured compression in
newtons. It labels the unloaded tare signal separately and marks the stop
phase. New bags also show vertical velocity and the speed guard. The
controller repeats its last measurement after stopping, so the plot ends
the measured force curve at that point.
