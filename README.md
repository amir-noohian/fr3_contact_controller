# FR3 contact control with ROS 2

This package provides two `ros2_control` effort controllers for the Franka
Research 3 (FR3). `JointEffortController` runs a Pinocchio-based
computed-torque experiment on joint 2. `CartesianForceController` regulates
downward tool force using joints 2 and 4. Start with mock bringup to verify
the installation, then connect the FR3 for a live test.

## Versions

| Component | Version or source |
| --- | --- |
| Workstation OS | Ubuntu 24.04 LTS (Noble) |
| Docker | Docker Engine 28.2.2 and Compose v2.36.2 were used during development |
| ROS | ROS 2 Jazzy, from the `ros:jazzy-ros-base` Docker image |
| Franka ROS 2 | `v3.6.1`, commit `8c946641bdedaf20c35604d8bc5a809117e4ed6c` |
| libfranka | `0.20.5`, selected by the Franka dependency manifest |
| franka_description | `2.9.0`, selected by the Franka dependency manifest |
| ros2_control | `jazzy` branch, imported from source by the Franka dependency manifest |
| Pinocchio | Jazzy package installed by rosdep in the image |
| FR3 system image | `5.9.2` on the development robot |
| Recording | rosbag2 with MCAP storage |

The setup script checks out the exact Franka ROS 2 revision above. Dependencies
listed by branch in its manifest, as well as the Jazzy base-image tag and apt
packages, can change between fresh builds. The pinned manifest lists all
upstream dependencies. [Franka ROS 2 v3.6.1](https://github.com/frankarobotics/franka_ros2/releases/tag/v3.6.1) · [Dependency manifest](https://github.com/frankarobotics/franka_ros2/blob/v3.6.1/dependency.repos)

For a physical FR3, open Franka Desk and check **Settings → Dashboard →
System Image**. Confirm that system image is compatible with libfranka
`0.20.5`. ROS 2 and libfranka run inside the container, so the workstation
only needs Git, Docker, and Compose for installation. [FR3 compatibility matrix](https://franka.de/fr3-compatibility-matrix)

## 1. Prepare the Ubuntu workstation

Check whether Docker is already installed:

```bash
git --version
docker compose version
sudo docker info --format '{{.ServerVersion}}'
```

If Docker Engine or Compose is missing, install them from Docker's Ubuntu apt
repository. On a fresh Ubuntu 24.04 host, run the following. If another Docker
distribution is installed, follow Docker's migration instructions first. [Docker Engine installation on Ubuntu](https://docs.docker.com/engine/install/ubuntu/)

```bash
sudo apt-get update
sudo apt-get install -y ca-certificates curl git
sudo install -m 0755 -d /etc/apt/keyrings
sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
sudo chmod a+r /etc/apt/keyrings/docker.asc

sudo tee /etc/apt/sources.list.d/docker.sources >/dev/null <<EOF_DOCKER
Types: deb
URIs: https://download.docker.com/linux/ubuntu
Suites: noble
Components: stable
Architectures: $(dpkg --print-architecture)
Signed-By: /etc/apt/keyrings/docker.asc
EOF_DOCKER

sudo apt-get update
sudo apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
sudo docker run --rm hello-world
sudo docker compose version
```

The guide uses `sudo docker` for host commands. If your account already has
Docker access, you can run those commands without `sudo`.

## 2. Clone and start the container

Run the clone and setup script as your regular user. The script writes your
user and group IDs to `.env` so files created from inside the container
belong to you on the host.

```bash
git clone https://github.com/amir-noohian/contact-control-franka-ros2.git
cd contact-control-franka-ros2
./scripts/setup_docker.sh
sudo docker compose build
sudo docker compose up -d --wait --wait-timeout 600
sudo docker compose exec franka_ros2_jazzy bash
```

`docker compose build` creates the image and installs the ROS dependencies.
`docker compose up` starts the container. Its entrypoint imports the source
dependencies, and `--wait` waits for that import to finish. The project
directory is mounted at `/ros2_ws/src/fr3_joint_controller`. The same host
checkout supplies the code and YAML files you edit in your IDE.

## 3. Build the ROS 2 workspace

Run these commands **inside the container**:

```bash
cd /ros2_ws
source /opt/ros/jazzy/setup.bash
echo "$ROS_DISTRO"
git -C src/franka_ros2 describe --tags --exact-match
git -C src/dependencies/libfranka describe --tags --exact-match
git -C src/dependencies/franka_description describe --tags --exact-match

colcon build --symlink-install --packages-up-to franka_bringup fr3_joint_controller \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

source /ros2_ws/install/setup.bash
ros2 pkg prefix franka_bringup
ros2 pkg prefix fr3_joint_controller
```

Expect `jazzy`, `v3.6.1`, `0.20.5`, and `2.9.0` from the version checks.
The package prefixes should be under `/ros2_ws/install`. Source
`/ros2_ws/install/setup.bash` in each new container shell before running
workspace packages.

## 4. Verify plugin discovery with mock hardware

In the first container shell, start Franka bringup:

```bash
ros2 launch franka_bringup franka.launch.py robot_type:=fr3 \
  robot_ip:=unused use_fake_hardware:=true
```

Leave that launch running. From another **host terminal**, enter the same
container from the cloned repository:

```bash
cd /path/to/contact-control-franka-ros2
sudo docker compose exec franka_ros2_jazzy bash
```

In that second container shell:

```bash
source /ros2_ws/install/setup.bash
ros2 control list_controller_types | grep fr3_joint_controller
ros2 run controller_manager spawner joint_effort_controller \
  --controller-manager /controller_manager \
  --param-file /ros2_ws/src/fr3_joint_controller/controller.yaml --inactive
ros2 control list_controllers
```

You should see both plugin types and an `inactive` instance of
`joint_effort_controller`. Mock bringup checks discovery and configuration.
Contact-force operation requires a backend with force feedback and the
correct tool geometry.

## 5. Connect the physical FR3

For hardware operation, use a wired Ethernet connection and configure the
workstation interface for the robot's FCI subnet. Follow Franka's real-time
kernel and network requirements. The container uses host networking and
shares the host kernel. [FCI requirements](https://frankarobotics.github.io/docs/requirements.html) · [Real-time kernel setup](https://frankarobotics.github.io/docs/doc/libfranka/docs/real_time_kernel.html)

Stop mock bringup with **Ctrl+C**. In Franka Desk, enable FCI and close any
standalone libfranka application that is using the robot. In the first
sourced container shell, enter the robot's FCI address when prompted:

```bash
read -r -p 'FR3 FCI IP address: ' ROBOT_IP
ros2 launch franka_bringup franka.launch.py robot_type:=fr3 robot_ip:="$ROBOT_IP"
```

In the second sourced shell:

```bash
ros2 topic echo /joint_states --once
ros2 control list_hardware_interfaces
```

Check for seven FR3 joint states and seven available, unclaimed arm effort
interfaces. The force controller also needs `fr3_tcp/force.x`,
`fr3_tcp/force.y`, and `fr3_tcp/force.z` with the default sensor name.

### Joint experiment

Run the inactive spawner command from step 4 against the live controller
manager. Activation starts joint 2's six-second experiment. Start with the
arm stationary, joint 2 clear to move in the positive direction, and the
physical stop accessible. Run the commands separately and deactivate after
the experiment.

```bash
ros2 control set_controller_state joint_effort_controller active
ros2 control set_controller_state joint_effort_controller inactive
```

### Cartesian force experiment

Follow the [Cartesian force controller guide](CARTESIAN_FORCE_CONTROL.md)
to copy the robot's tool and stiffness transforms, stage the contact pose,
load the controller inactive, and record a run. Deactivate the joint
experiment before transferring control to the force plugin.

## 6. Plot a recording

The [example bag](joint2_tracking_run) and [reference plot](joint2_tracking_run.png)
are bundled in the repo. To record a new joint tracking bag, run this in a
separate sourced container shell before activation, then press **Ctrl+C**
after the controller has been deactivated:

```bash
cd /ros2_ws/src/fr3_joint_controller
ros2 bag record -o joint2_tracking_run_new /joint_effort_controller/joint2_tracking
ros2 bag info joint2_tracking_run_new
```

Run the interactive plotter from the repository on an Ubuntu desktop. The
plotter reads the MCAP bag directly and opens a window.

```bash
sudo apt-get install -y python3-venv python3-tk
python3 -m venv ~/.venvs/fr3-plot
source ~/.venvs/fr3-plot/bin/activate
python -m pip install rosbags matplotlib
python scripts/plot_joint_tracking.py joint2_tracking_run
```

## Troubleshooting and shutdown

- **Compose cannot connect to the Docker daemon.** Use `sudo docker compose`
  and check that the Docker service is running.
- **The container is still starting or exits.** Inspect
  `sudo docker compose logs franka_ros2_jazzy` for dependency import errors
  and check the host's network access to the upstream repositories.
- **ROS cannot find the package or plugin.** Source
  `/ros2_ws/install/setup.bash` after the build and restart bringup from that
  sourced shell. If you changed the controller code, rebuild before
  restarting bringup.
- **FCI reports a timeout or a library mismatch.** Check the FCI address,
  wired network, FCI status in Desk, and the libfranka compatibility matrix.

Stop the launch with **Ctrl+C**, then from the repository on the host run
`sudo docker compose stop`. This preserves the container workspace for the
next `docker compose up -d`. Files under the project bind mount also remain
on the host if you remove the container with `docker compose down`.
