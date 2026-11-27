# FR3 ROS 2 installation and setup

## 1. Check the requirements

| Component | Version |
| --- | --- |
| Host OS | Ubuntu 24.04 LTS |
| Docker | Docker Engine 28.2.2 and Compose v2.36.2 used during development |
| ROS 2 | Jazzy, provided by the Docker image |
| Franka ROS 2 | `v3.6.1` |
| libfranka | `0.20.5` |
| franka_description | `2.9.0` |
| ros2_control | `jazzy` branch from the upstream manifest |
| FR3 system image | `5.9.2` on the development robot |

Install Git, Docker Engine, and the Compose plugin on the host. The container
provides ROS 2, libfranka, and Pinocchio. See [Docker installation on Ubuntu](https://docs.docker.com/engine/install/ubuntu/)
and the [Franka ROS 2 dependency manifest](https://github.com/frankarobotics/franka_ros2/blob/v3.6.1/dependency.repos).

## 2. Start the container

Run on the host. Drop `sudo` from Docker commands if your user has daemon access.

```bash
git clone https://github.com/amir-noohian/contact-control-franka-ros2.git
cd contact-control-franka-ros2
./scripts/setup_docker.sh
sudo docker compose build
sudo docker compose up -d --wait --wait-timeout 600
sudo docker compose exec franka_ros2_jazzy bash
```

The setup script fetches the pinned Franka ROS 2 release. The container imports
its source dependencies at startup. If startup fails, check
`sudo docker compose logs franka_ros2_jazzy`.

## 3. Build and verify

Run inside the container:

```bash
cd /ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to franka_bringup fr3_contact_controller \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/setup.bash
ros2 pkg prefix franka_bringup
ros2 pkg prefix fr3_contact_controller
```

Both package paths should be under `/ros2_ws/install`. Source
`/ros2_ws/install/setup.bash` in each new container shell.

## 4. Start Franka bringup

For a check without a robot, run inside the container:

```bash
ros2 launch franka_bringup franka.launch.py robot_type:=fr3 \
  robot_ip:=unused use_fake_hardware:=true
```

For the physical FR3, confirm the system image in **Franka Desk → Settings →
Dashboard**, configure the workstation's wired FCI network, and enable FCI.
Stop mock bringup before starting the hardware launch. See the
[FR3 compatibility matrix](https://franka.de/fr3-compatibility-matrix) and
[real-time kernel setup](https://frankarobotics.github.io/docs/doc/libfranka/docs/real_time_kernel.html).

```bash
read -r -p 'FR3 FCI IP address: ' ROBOT_IP
ros2 launch franka_bringup franka.launch.py robot_type:=fr3 robot_ip:="$ROBOT_IP"
```

In a second sourced container shell, verify feedback and plugin discovery:

```bash
ros2 topic echo /joint_states --once
ros2 control list_hardware_interfaces
ros2 control list_controller_types | grep fr3_contact_controller
```

For tool and stiffness frame configuration, see the
[Cartesian force controller setup](CARTESIAN_FORCE_CONTROL.md),
[Cartesian hybrid controller setup](CARTESIAN_HYBRID_CONTROL.md), or
[Cartesian hybrid IAC1 controller setup](CARTESIAN_HYBRID_IAC1_CONTROL.md).
