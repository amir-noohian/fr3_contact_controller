# FR3 contact control with ROS 2

This ROS 2 Jazzy package provides two effort controllers for the Franka FR3.
`JointEffortController` runs a Pinocchio-based computed-torque experiment on
joint 2. `CartesianForceController` regulates downward tool force using
joints 2 and 4. Both use standard ros2_control joint interfaces.

## Set up Docker

On an Ubuntu 24.04 workstation with Git, Docker Engine, and the Compose plugin,
run these commands as your regular user. Use `sudo` for the Docker commands if
your account needs it.

```bash
git clone https://github.com/amir-noohian/contact-control-franka-ros2.git
cd contact-control-franka-ros2
./scripts/setup_docker.sh
docker compose build
docker compose up -d --wait --wait-timeout 600
docker compose exec franka_ros2_jazzy bash
```

The setup script fetches Franka ROS 2 v3.6.1 and sets the container user IDs
to match your workstation. The container imports the upstream dependency
manifest, which specifies libfranka 0.20.5. If startup fails, check
`docker compose logs franka_ros2_jazzy` for the dependency import result.

Inside the container, build and verify the workspace:

```bash
cd /ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to franka_bringup fr3_joint_controller \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/setup.bash
ros2 pkg prefix fr3_joint_controller
```

## Discover the plugins without a robot

Launch Franka bringup with mock hardware:

```bash
ros2 launch franka_bringup franka.launch.py robot_type:=fr3 \
  robot_ip:=unused use_fake_hardware:=true
```

Open a second shell with `docker compose exec franka_ros2_jazzy bash`, source
`/ros2_ws/install/setup.bash`, then run:

```bash
ros2 control list_controller_types | grep fr3_joint_controller
ros2 run controller_manager spawner joint_effort_controller \
  --param-file /ros2_ws/src/fr3_joint_controller/controller.yaml --inactive
ros2 control list_controllers
```

Mock hardware checks plugin discovery and loading. A force-control setup
also needs the three force state interfaces and configured frame transforms.

## Use the controllers on the FR3

Confirm the robot's system image is compatible with libfranka 0.20.5 and
that the workstation meets Franka's network and real-time requirements.
Enable FCI in Franka Desk. Stop mock bringup, then set `ROBOT_IP` to the
robot's FCI address and launch hardware bringup:

```bash
ros2 launch franka_bringup franka.launch.py robot_type:=fr3 robot_ip:="$ROBOT_IP"
```

In a second sourced shell, check `ros2 topic echo /joint_states --once` and
`ros2 control list_hardware_interfaces`. Use the inactive spawner command above
to load the joint experiment. Activation begins its six-second motion, so start
from a stationary pose with clearance for joint 2. Deactivate after the run.

```bash
ros2 control set_controller_state joint_effort_controller active
ros2 control set_controller_state joint_effort_controller inactive
```

The [Cartesian force controller guide](CARTESIAN_FORCE_CONTROL.md) covers its
required transform parameters, contact setup, inactive loading, and telemetry.

## Plot the example recording

The [example ROS bag](joint2_tracking_run) includes a run from the joint
experiment. The [reference PNG](joint2_tracking_run.png) shows that recording.
Run the interactive plotter on a desktop:

```bash
python3 -m venv ~/.venvs/fr3-plot
source ~/.venvs/fr3-plot/bin/activate
python -m pip install rosbags matplotlib
python scripts/plot_joint_tracking.py joint2_tracking_run
```
