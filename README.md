# arm7_moveit_gazebo

The "stock" infrastructure for a 7-DOF arm: the **robot description** + **Ignition
Gazebo / ros2_control** bringup, and a **MoveIt 2** motion-planning config with a few
C++ task demos. This is the platform the kinematics/drawing demos sit on, extracted
from my 7-DOF arm thesis workspace.

Two ROS 2 packages:

| Package | What it is |
|---|---|
| `arm_bot` | URDF/Xacro + meshes, the Gazebo plugin + velocity `JointTrajectoryController` config, and launch files for Gazebo, controllers, and RViz. |
| `arm_moveit_config` | MoveIt 2 config (SRDF, KDL kinematics, OMPL/CHOMP/Pilz planners, controller mappings) and C++ demos: `text_trajectory` (draw ECAM), `circle_trajectory`, `square_trajectory`, `cartesian_move`, `move`, `tf_broadcast`. |

## Build

```bash
cd ~/ros2_ws/src && git clone https://github.com/piranut-op/arm7_moveit_gazebo.git
cd ~/ros2_ws && colcon build && source install/setup.bash
```

Needs ROS 2 Humble + MoveIt 2; the Gazebo bringup also needs Ignition Gazebo,
`ros_gz`, and `ign_ros2_control`.

## Run

```bash
# Gazebo physics + controllers
ros2 launch arm_bot gazebo.launch.py
ros2 launch arm_bot bot_controller.launch.py     # controller_manager + spawners

# MoveIt 2 (fake hardware)
ros2 launch arm_moveit_config demo.launch.py     # RViz MoveIt motion planning
ros2 launch arm_moveit_config draw.launch.py     # full stack + a demo (default: draw "ECAM")
#   draw.launch.py node:=text_trajectory|circle_trajectory|square_trajectory|cartesian_move|move|tf_broadcast|none
```

## Notes

- Planning group `arm` (7 joints), tip link `ee`, named states `home`/`bend`.
  **Joint 6 has tight limits `[-0.489, 0.262]` rad.**
- `arm_moveit_config` depends on `arm_bot` for the URDF (`$(find arm_bot)/urdf/arm.xacro`)
  and the SRDF robot name is `arm_bot` — hence the package keeps that name.
- Meshes total ~48 MB (plain git is fine).

## License

MIT — see [LICENSE](LICENSE).
