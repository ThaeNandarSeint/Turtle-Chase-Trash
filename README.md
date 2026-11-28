# turtle_patrol

A ROS 2 (Jazzy) learning project built on turtlesim. `turtle1` patrols a
shape (square, triangle, circle or star) with a green pen. When "trash"
turtles appear, it switches to a red pen, chases the nearest one, collects
it and then goes back to patrolling. Each collection raises the score.

## Architecture

```
                       /spawn, /kill  (turtlesim/srv)
       +----------------+ ------------------------------> +-----------------+
       | trash_spawner  |                                 |    turtlesim    |
       |                |                                 |  (turtlesim_    |
       | timer: spawn   |                                 |     node)       |
       | timer: publish |                                 |                 |
       +----------------+                                 +-----------------+
         |          ^                                       |   ^       ^
         |          |  /collect_trash                       |   |       |
         |          |  (CollectTrash srv)    /turtle1/pose  |   |       | /turtle1/set_pen
         |          |                        (Pose)         |   |       | (SetPen srv)
         |  /trash_spots                                    |   |       |
         |  (TrashSpotArray @ 2 Hz)                         v   |       |
         |          |                        +------------------+--+    |
         +----------+----------------------> |  patrol_controller  | ---+
                    +----------------------- |                     |
                                             |  PATROL <--> CHASE  |
     ros2 service call /set_shape  ------->  |  timer: 20 Hz loop  |
     ros2 param set /patrol_controller ...-> +---------------------+
                                                        |
                                                        | /turtle1/cmd_vel (Twist @ 20 Hz)
                                                        v
                                                    turtlesim
```

| Package | Type | Contents |
|---|---|---|
| `turtle_patrol_interfaces` | ament_cmake | `TrashSpot.msg`, `TrashSpotArray.msg`, `CollectTrash.srv`, `SetShape.srv` |
| `turtle_patrol` | ament_python | `trash_spawner`, `patrol_controller` nodes; ROS-free `shapes.py`, `control.py`; pytest tests |
| `turtle_patrol_bringup` | ament_python | `launch/patrol.launch.py`, `config/patrol_params.yaml` |

**State machine** (in `patrol_controller`):

```
         trash exists && chase_enabled
  PATROL ----------------------------> CHASE
     ^                                   |  nearest trash within catch_distance
     |   no trash left || !chase_enabled |  -> call /collect_trash (async)
     +-----------------------------------+
```

## Build

Run each new terminal's commands from this folder (the colcon workspace).

```bash
eval "$(pixi shell-hook --manifest-path ~/my_ros_ws/pixi.toml)"
```
```bash
colcon build
```
```bash
source install/setup.zsh
```
```bash
colcon test && colcon test-result --verbose
```

Notes:
- If building the interfaces fails with a missing-compiler error, add the toolchain:
  `pixi add --manifest-path ~/my_ros_ws/pixi.toml cmake compilers ninja pkg-config make`
- When rebuilding, colcon may print `install_name_tool: no LC_RPATH ...`. That
  is harmless macOS noise from reinstalling the interface libraries.
- `src/turtle_patrol/pytest.ini` turns off the `launch_testing` pytest plugins,
  which crash with the pytest 9 in the Pixi env. Our tests don't use them.

## Run

```bash
ros2 launch turtle_patrol_bringup patrol.launch.py
```

Override the YAML from the command line:

```bash
ros2 launch turtle_patrol_bringup patrol.launch.py shape:=star chase_enabled:=false
```

Or run the nodes one by one, each in its own terminal (after the two setup lines above):

```bash
ros2 run turtlesim turtlesim_node
```
```bash
ros2 run turtle_patrol trash_spawner
```
```bash
ros2 run turtle_patrol patrol_controller --ros-args -p shape:=triangle
```

All parameters and their meaning are in
[`config/patrol_params.yaml`](src/turtle_patrol_bringup/config/patrol_params.yaml).

## Try it

With the launch file running, open a second terminal, activate the
environment and source `install/setup.zsh`, then:

See where the trash is:
```bash
ros2 topic echo /trash_spots
```

Change the shape (and size) with the custom service:
```bash
ros2 service call /set_shape turtle_patrol_interfaces/srv/SetShape "{shape: triangle, size: 2.5}"
```
`size: 0` (or leaving it out) keeps the current size:
```bash
ros2 service call /set_shape turtle_patrol_interfaces/srv/SetShape "{shape: circle}"
```

Change it through parameters instead (validated live):
```bash
ros2 param set /patrol_controller shape star
```
```bash
ros2 param set /patrol_controller size 4.0
```
Invalid values are rejected with a reason:
```bash
ros2 param set /patrol_controller shape hexagon
```

Pause chasing (trash piles up), then resume:
```bash
ros2 param set /patrol_controller chase_enabled false
```
```bash
ros2 param set /patrol_controller chase_enabled true
```

Inspect the system:
```bash
ros2 param list /patrol_controller
```
```bash
ros2 node info /patrol_controller
```
```bash
ros2 topic hz /turtle1/cmd_vel
```
```bash
rqt_graph
```

Collect a trash turtle by hand:
```bash
ros2 service call /collect_trash turtle_patrol_interfaces/srv/CollectTrash "{name: trash_1}"
```

See debug logs (waypoints reached, collect calls):
```bash
ros2 run turtle_patrol patrol_controller --ros-args --log-level patrol_controller:=debug
```

Run just the unit tests, fast:
```bash
cd src/turtle_patrol && python -m pytest -q
```

Tip: parameters are strictly typed. Write `size 4.0`, not `size 4`, or the
change is rejected as the wrong type.
