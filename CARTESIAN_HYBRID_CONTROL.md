# Cartesian hybrid contact controller

`fr3_contact_controller/CartesianHybridController` ports the contact run from
`contact-control-franka/src/cartesian_hybrid_control.cpp`. Position the tool
manually above a horizontal surface. On activation the controller holds the
joint angles while collecting 250 ms of unloaded force samples. Once tared,
it starts a one-way quintic trajectory in base-frame X and ramps compression
in base-frame Z. After reaching the X endpoint it holds there, unloads the
force, and slews the outgoing efforts to zero.

The X wrench uses acceleration feedback, the reduced X/Z task inertia and
Coriolis bias from Pinocchio, and a filtered Jacobian derivative. The X
integral is enabled after the move. The Z wrench uses the original
feedforward-plus-PI force law. The supplied YAML sets the Z feedback gains
to zero as in the standalone hybrid config. Both wrench components map
through the tool Jacobian to joints 2 and 4. The other five joints hold
their activation angles.

## Configure and load

Set the signed X displacement with `x_offset_m` in the
[hybrid YAML](cartesian_hybrid_controller.yaml). Negative values move
in the other direction. The YAML also sets the move duration, endpoint
hold, and force ramp. Check that the full tool path and surface are clear
for the selected displacement.

Build the package, restart Franka bringup, and source the workspace in a
second container shell. The same Franka state broadcaster and tool
transforms are used as in the
[force controller setup](CARTESIAN_FORCE_CONTROL.md). Pinocchio uses the
inertias in `robot_description`, including any modeled tool.

```bash
cd /ros2_ws/src/fr3_contact_controller
ros2 run controller_manager spawner cartesian_hybrid_controller \
  --param-file "$PWD/cartesian_hybrid_controller.yaml" --inactive
ros2 control list_controllers
```

Deactivate other arm command controllers before activation. The tool
should be stationary, unloaded, and within 10 mm of the surface. Once
activated, contact must be confirmed within four seconds or 10 mm of
vertical travel. The controller also checks contact loss, joint excursion,
X tracking error, speed, and Jacobian conditioning.

```bash
ros2 control set_controller_state cartesian_hybrid_controller active
```

After the run, deactivate the controller to release the effort interfaces:

```bash
ros2 control set_controller_state cartesian_hybrid_controller inactive
```

## Record and plot

Start recording in a second container shell before activating:

```bash
cd /ros2_ws/src/fr3_contact_controller
mkdir -p data/cartesian_hybrid_controller
ros2 bag record -o data/cartesian_hybrid_controller/hybrid_tracking_run \
  /cartesian_hybrid_controller/force_tracking /joint_states
```

After deactivating, stop the recorder with Ctrl+C. From the package
directory on the Ubuntu host, use your plotting environment:

```bash
python scripts/plot_cartesian_hybrid_controller.py data/cartesian_hybrid_controller/hybrid_tracking_run
```

The hybrid topic appends X reference position (m), reference velocity
(m/s), measured velocity (m/s), and requested X wrench (N) to the
[force telemetry](CARTESIAN_FORCE_CONTROL.md#record-a-run). Stop codes
15 and 16 indicate an X tracking error and X speed limit, respectively.
