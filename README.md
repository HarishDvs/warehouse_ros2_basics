# warehouse_ros2_basics

A pretend warehouse robot and a small task dispatcher, written in C++ with ROS 2 Jazzy.

The dispatcher works through a list of shelf pick-ups. Before each one it asks the robot for its battery level. If the battery is low it sends the robot to the charger first. The robot drives to each shelf, reports progress, and publishes its position.

There is no simulator or physics yet. The point is to learn how ROS 2 nodes talk to each other. Project 2 adds Gazebo and Nav2.

```
               /robot_state  (topic, 2 Hz)
      ┌──────────────────────────────────────────┐
      │                                          ▼
┌─────┴──────┐   /get_battery  (service)   ┌─────────────────┐
│  amr_node  │◄────────────────────────────┤ task_dispatcher │
│ (robot)    │   /go_to_shelf  (action)    │ (fleet manager) │
│            │◄────────────────────────────┤                 │
└────────────┘   goal, feedback, result    └─────────────────┘
        ▲                                           ▲
        └──── config/warehouse.yaml (parameters) ───┘
```

## What each ROS 2 idea looks like here

| Concept | Where | What it does |
|---|---|---|
| Custom interfaces | `warehouse_interfaces/` | `RobotState.msg`, `GetBattery.srv`, `GoToShelf.action` |
| Topic (publish) | `amr_node` → `/robot_state` | Position, battery and status, twice a second |
| Topic (subscribe) | `task_dispatcher` | Keeps the latest robot position |
| Service | `/get_battery` | Quick question, quick answer |
| Action | `/go_to_shelf` | Long job with progress feedback; can be cancelled or rejected |
| Parameters | `config/warehouse.yaml` | Speed, battery rates, shelf layout, task list |
| Launch file | `launch/warehouse.launch.py` | Starts both nodes with their parameters |
| Timers, single thread | both nodes | Nothing blocks; async calls reply through callbacks |

## Build and run

Needs Ubuntu 24.04 with ROS 2 Jazzy. WSL2 on Windows works. To install ROS 2, run `bash scripts/install_ros2_jazzy.sh` once.

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch warehouse_basics warehouse.launch.py
```

You should see the robot visit each shelf, stop at the charger once before the last task, and then the dispatcher report that all tasks are done.

## Poke at it from the command line

Run these in a second terminal while the launch file is running. Run `source ~/ros2_ws/install/setup.bash` in that terminal first.

```bash
ros2 node list
ros2 topic echo /robot_state
ros2 topic hz /robot_state
ros2 service call /get_battery warehouse_interfaces/srv/GetBattery
ros2 param get /amr_node speed_mps
ros2 param list /task_dispatcher
rqt_graph                       # picture of who talks to whom
```

To drive the robot yourself, run only the robot and send it goals:

```bash
ros2 run warehouse_basics amr_node --ros-args --params-file \
  ~/ros2_ws/src/warehouse_ros2_basics/warehouse_basics/config/warehouse.yaml
ros2 action send_goal --feedback /go_to_shelf warehouse_interfaces/action/GoToShelf "{shelf_id: B2}"
ros2 action send_goal /go_to_shelf warehouse_interfaces/action/GoToShelf "{shelf_id: Z9}"   # rejected
```

Press Ctrl+C during a `send_goal` to cancel it, and watch the robot stop.

## Layout

```
warehouse_interfaces/   msg, srv and action definitions
warehouse_basics/
  src/amr_node.cpp          the robot: publisher, service server, action server
  src/task_dispatcher.cpp   the manager: subscriber, service client, action client
  launch/warehouse.launch.py
  config/warehouse.yaml
scripts/install_ros2_jazzy.sh
```

## Exercises (do these, commit each one)

1. **Runtime tasks.** Add an `/add_task` service to the dispatcher so you can queue shelves while it runs.
2. **Nearest task first.** Use the latest `/robot_state` to pick the closest shelf instead of the first in the list.
3. **Two robots.** Start two `amr_node`s in different namespaces (`/amr_01`, `/amr_02`) from the launch file. Make the dispatcher give each robot its own tasks. This is the first step toward a fleet manager.
4. **QoS.** Make `/robot_state` best-effort, then check what changes with `ros2 topic info -v /robot_state`. Try subscribing with a reliable subscriber and see what happens.
5. **Unit tests.** Move the straight-line motion and battery maths into a header. Test it with GoogleTest (`ament_cmake_gtest`).
6. **Dead battery.** At the moment the dispatcher stops if a goal fails. Make it send a "rescue" message instead, and let the robot recover.

## License

MIT
