# FR3 contact control with ROS 2

This ROS 2 Jazzy package provides two effort controllers for the Franka FR3.
`JointEffortController` runs a Pinocchio-based computed-torque experiment on
joint 2. `CartesianForceController` regulates downward tool force using
joints 2 and 4. Both use standard ros2_control joint interfaces.

Clone this repository as `fr3_joint_controller` in the source workspace used
by your Franka ROS 2 installation. In the Franka Compose setup, that is
inside the `franka_ros2` checkout on the host, mounted at `/ros2_ws/src`
in the container. The package was developed with Franka ROS 2 v3.6.1.

Build from the sourced ROS workspace:

```bash
colcon build --symlink-install --packages-select fr3_joint_controller --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

The [Cartesian force controller guide](CARTESIAN_FORCE_CONTROL.md) covers
frame configuration, inactive loading, and telemetry. The joint experiment's
plugin parameters are in [controller.yaml](controller.yaml).

To view a joint tracking bag on a desktop with `rosbags` and `matplotlib`
installed, run `python scripts/plot_joint_tracking.py /path/to/bag`.
