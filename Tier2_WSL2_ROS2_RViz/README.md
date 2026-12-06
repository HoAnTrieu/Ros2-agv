# Tier 2 - WSL2 / ROS 2 Humble / RViz2

RViz2 configuration, URDF reference, chassis mesh, and a small WSL2 setup
example for the 4-wheel Mecanum AGV. The robot itself runs the ROS 2 nodes
(Tier 3); this tier is the visualization workstation.

## Contents

```
Tier2_WSL2_ROS2_RViz/
├── setup_wsl2_ros2.sh                  # copies assets, installs missing runtime packages
├── setup_wsl2_windows.bat              # thin WSL launcher for the script above
├── start_rviz.sh                       # opens mapping or nav2 config
├── dds/
│   ├── cyclonedds.lan.example.xml      # tracked multicast template
│   └── cyclonedds.peers.example.xml    # tracked template for manual peers
└── robot/
    ├── agv.urdf
    ├── rviz_mapping.rviz
    ├── rviz_nav2.rviz
    └── meshes/agv_chassis_m.stl
```

## Provenance

Copied from `THE_3_DAY_SOURCE/AGV_MECANUM_PACKAGE/Tier2_WSL2_ROS2_RViz`.
The authored RViz configs, URDF, and mesh are preserved, with these safe
changes:

- the setup script now runs as the normal WSL account and installs assets to
  `$HOME/robot`, not `/root/robot` (ordinary users cannot read `/root`);
- it no longer adds ROS apt keys/repositories, mutates `~/.bashrc`, or deals
  with SSH material;
- the DDS runtime name `cyclonedds.xml` is gitignored, so the publishable
  template is `dds/cyclonedds.lan.example.xml`;
- `robot/agv.urdf` now uses the same mesh URI as the robot's published URDF
  (`package://mecanum_base/urdf/agv_chassis.stl`).

## Run

### Prerequisite

Install ROS 2 Humble in WSL2 first, using the official Ubuntu instructions:

<https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html>

The setup script expects `/opt/ros/humble/setup.bash` and the official ROS apt
repository to exist already. It does not bootstrap keys or repositories.

### Install the workstation assets

Run as your **normal WSL user** (not with `sudo`). The script uses `sudo` only
for missing apt packages:

From Windows:

```powershell
wsl -d Ubuntu-22.04 -- bash /mnt/c/path/to/Tier2_WSL2_ROS2_RViz/setup_wsl2_ros2.sh
```

Or double-click `setup_wsl2_windows.bat`. From inside WSL:

```bash
cd /mnt/c/path/to/Tier2_WSL2_ROS2_RViz
bash setup_wsl2_ros2.sh
```

Assets go to `$HOME/robot`; override with `AGV_ROBOT_DIR` if needed.

### Open RViz2

```bash
source "$HOME/robot/setup_env.sh"
cd /mnt/c/path/to/Tier2_WSL2_ROS2_RViz
bash start_rviz.sh mapping           # SLAM view
bash start_rviz.sh nav2              # Nav2 view
```

`start_rviz.sh` also works directly from the checkout: it uses the local
`robot/` configs and the tracked LAN DDS template.

## DDS / networking

- `dds/cyclonedds.lan.example.xml` is the tracked multicast template. Setup
  copies it to `$HOME/robot/dds/cyclonedds.xml`, which is gitignored.
- `start_rviz.sh` uses `CYCLONEDDS_URI` if set, then
  `$AGV_ROBOT_DIR/dds/cyclonedds.xml`, then the tracked template.
- WSL2's default NAT networking can block DDS multicast between the distro and
  the robot. If discovery fails, copy `dds/cyclonedds.peers.example.xml` and
  fill in `YOUR_INTERFACE`, `ROBOT_IP`, and `WORKSTATION_IP` with your own
  values; point `CYCLONEDDS_URI` at the edited file. Do not commit real
  addresses.

## RViz mesh and URDF behaviour

Both `rviz_mapping.rviz` and `rviz_nav2.rviz` configure RobotModel with
`Description Source: Topic` and `Description Topic: /robot_description`.
Therefore RViz does **not** read the local `robot/agv.urdf` for normal
operation: it displays the URDF published by `robot_state_publisher` on the Pi.
The Pi's URDF references
`package://mecanum_base/urdf/agv_chassis.stl`, and the local `agv.urdf` now uses
the same URI for consistency.

The local `robot/meshes/agv_chassis_m.stl` is a reference asset. It is not
loaded by RViz while RViz is subscribing to `/robot_description`. For a
standalone local preview, run `robot_state_publisher` with the `mecanum_base`
package and its mesh installed, or change the URI in `robot/agv.urdf` to a
`file://` path readable by your user.

## SSH access (own agent, no forwarding)

Use your own SSH agent and standard host verification; do not copy project keys
or `known_hosts`, and do not enable agent forwarding:

```bash
ssh-add        # add your default key to your local agent, if needed
ssh <user>@<robot-host>
```

Verify the host key fingerprint out-of-band on first connection and let SSH
store it in your own `known_hosts`. Do **not** use
`StrictHostKeyChecking=no`.

## Notes

- The URDF arrives on `/robot_description`, but the mesh does not travel with
  the topic. To display `package://mecanum_base/urdf/agv_chassis.stl`, install
  the same `mecanum_base` package in a local WSL workspace and source that
  workspace's `install/setup.bash` before starting RViz. No robot nodes need to
  run on the workstation.

- `LIBGL_ALWAYS_SOFTWARE=1` and `MESA_GL_VERSION_OVERRIDE=4.1` are set by
  `start_rviz.sh` as a WSLg fallback. Override them if your GPU path is stable.

## Safety note

The controller watchdog and software STOP are **not physical E-stops**. The
RViz Nav2 goal tool can command the robot to move, and the Tier 1 calibration
GUIs can command wheel motion. Before sending a goal or running calibration,
lift the wheels off the floor or remove motor power, and keep a physical
disconnect / E-stop within reach.

## What was intentionally omitted

- Private/public SSH keys, `known_hosts`, and SSH runtime helpers.
- Hard-coded server, workstation, and VPN addresses, and any machine-specific
  network-interface binding (replaced by tracked templates).
- User-specific `/root` or `/home/<user>` asset paths; assets now default to
  the invoking account's `$HOME/robot`.
- Build artifacts, virtual environments, and any captured maps/logs/databases.
