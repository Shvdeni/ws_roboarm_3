# Roboarm ROS 2 Workspace

ROS 2 Jazzy workspace for the SolidWorks-exported robot arm in `ArmAssemURDF`.
It includes a Gazebo table with objects, a live distance topic, and MoveIt
commands for following X/Y paths while keeping the tool 10 cm above the surface.

## Packages

- `roboarm_description`: URDF/xacro, meshes, RViz display, Gazebo control tags.
- `roboarm_moveit_config`: MoveIt 2 planning, IK, limits, RViz config.
- `roboarm_gazebo`: Gazebo table world and ros2_control controllers.
- `roboarm_control`: commands for moving the tool and following surfaces.

Notes:

- `tool_tip` is fixed to `Sensor_Link` at `xyz="0 -0.15 0"`.
- `/surface_distance` is a bridged Gazebo `LaserScan` topic used for live Z correction.
- Robot base is at world `(0, -0.5, 1.0)` and rotated 90 degrees right around Z.
- Motion targets use the `world` frame.

## Build

```bash
cd ~/ws_roboarm_3
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

After changing only `roboarm_control`:

```bash
colcon build --packages-select roboarm_control
source install/setup.bash
```

## Terminal Setup

Run this in each new terminal before commands below:

```bash
cd ~/ws_roboarm_3
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

## View Robot

Robot only:

```bash
ros2 launch roboarm_description display.launch.py
```

MoveIt with RViz:

```bash
ros2 launch roboarm_moveit_config move_group.launch.py
```

## Gazebo

Terminal 1, start Gazebo with the table and centered prism, then keep it running:

```bash
ros2 launch roboarm_gazebo gazebo.launch.py
```

Wait for:

```text
Configured and activated arm_controller
Configured and activated joint_state_broadcaster
```

If execution fails with `Action client not connected to action server`, Gazebo is not ready yet.

## Move One Point

Terminal 2:

```bash
ros2 launch roboarm_control move_tool_tip_gazebo.launch.py x:=-0.2 y:=-0.05 z:=1.10 execute:=1
```

Use `execute:=0` to plan only.

## Follow Surface In S Shape

With Gazebo running:

```bash
ros2 launch roboarm_control move_tool_tip_s_gazebo.launch.py
```

This follows the commanded X/Y S path. Z is not calculated from the object
shape. At each small X/Y step, `move_tool_surface_follow` reads
`/surface_distance`, corrects Z, and keeps the tool 10 cm above whatever object
is under the distance ray.

Default X/Y path:

```text
(-0.25, -0.25)
( 0.25, -0.25)
( 0.25, -0.35)
(-0.25, -0.35)
```

Edit `START_X_M`, `END_X_M`, `START_Y_M`, `ROW_SHIFT_M`, `PASS_COUNT`,
`CLEARANCE`, `XY_STEP`, and motion settings at the top of
`src/roboarm_control/launch/move_tool_tip_s_gazebo.launch.py`.

Dry run:

```bash
ros2 launch roboarm_control move_tool_tip_s_gazebo.launch.py execute:=0
```

## Manual Multiple Moves

Terminal 2, start MoveIt once:

```bash
ros2 launch roboarm_moveit_config move_group.launch.py use_rviz:=false use_joint_state_publisher:=false use_sim_time:=true
```

Terminal 3, send targets:

```bash
ros2 launch roboarm_control move_tool_tip.launch.py x:=-0.2 y:=-0.05 z:=1.10 execute:=1 use_sim_time:=true
```

## Motion Behavior

`move_tool_tip` targets `tool_tip` and keeps `Joint_4_Link` local X vertical.
The surface follower samples X/Y every 1 cm by default, reads the current
distance, and adjusts Z toward the configured 10 cm clearance. The solver allows
10 mm position tolerance because exact XYZ plus the vertical constraint can
over-constrain this 4-DOF arm.

## Verified

- Full workspace build succeeds.
- Gazebo spawns the robot/table/object, bridges `/surface_distance`, and activates both controllers.
- S-shape surface following keeps Z driven by distance readings instead of object geometry.
