# Fixed-wing ArduPilot SITL + ROS 2 path planning

A simulated ArduPlane aircraft flown from ROS 2. One ROS 2 node plans a path around a
no-fly zone with A* and sends the aircraft along it, waypoint by waypoint. Mission Planner
on Windows shows the flight.

![The flight in Mission Planner](docs/flight.jpg)

The purple line is the flown track: take-off at the bottom, then north-east, north and
north-west around the no-fly zone (300 m radius, centred 1200 m north and 300 m east of
home) to the goal 2400 m north and 600 m east. The zone itself is not drawn on the map.

## What runs where

```
 Windows                       WSL (Debian) > Docker container "ardu-sim"
+-----------------+           +-----------------------------------------------------+
| Mission Planner | <-------> | arduplane        the autopilot + a simulated plane  |
+-----------------+  MAVLink  |    ^                                                |
                     TCP 5762 |    |  DDS over UDP 2019                             |
                              | micro_ros_agent  makes ArduPilot the ROS 2 node /ap |
                              |    ^                                                |
                              |    |  ROS 2 topics and services                     |
                              | fw_mission       my node: plans with A*, flies it   |
                              +-----------------------------------------------------+
```

`start_sim.sh` starts `arduplane`, `micro_ros_agent` and MAVProxy (a headless ground
station the simulator waits for) with one ROS 2 launch file. `fly.sh` builds and starts
my node.

## Run it

1. Open a Debian (WSL) terminal and leave it open. WSL shuts down about a minute after
   its last terminal closes, and the simulator goes with it.
2. Start a fresh simulator. The very first run builds the Docker image, which takes about
   20 minutes and 10 GB. After that it takes a few seconds.
   ```bash
   cd ~/dev/ardupilot-ros2-sitl
   ./run.sh
   ```
3. Mission Planner: in the top-right corner pick **TCP**, click **CONNECT**, host
   `127.0.0.1`, port `5762`. Zoom the map out to level 15 to see the whole flight.
4. Fly (about two and a half minutes):
   ```bash
   ./fly.sh
   ```

What `./fly.sh` prints (timestamps and progress lines removed):

```
Starting >>> fw_path_planner
Finished <<< fw_path_planner [5.10s]
[fw_mission]: waiting for ArduPilot (/ap) services
[fw_mission]: arming (can take a minute while the position estimate settles)
[fw_mission]: armed. home: lat -35.363262, lon 149.165237, 584 m above sea level
[fw_mission]: taking off
[fw_mission]: airborne at 141 m north, -48 m east. planning
[fw_mission]: A* path, 4 waypoints: [(900, 900), (1500, 900), (1800, 600), (2400, 600)]
[fw_mission]: waypoint 1/4: 900 m north, 900 m east
[fw_mission]: reached waypoint 1
[fw_mission]: waypoint 2/4: 1500 m north, 900 m east
[fw_mission]: reached waypoint 2
[fw_mission]: waypoint 3/4: 1800 m north, 600 m east
[fw_mission]: reached waypoint 3
[fw_mission]: waypoint 4/4: 2400 m north, 600 m east
[fw_mission]: reached waypoint 4
[fw_mission]: closest approach to zone centre: 564 m (zone radius 300 m)
[fw_mission]: mission complete
```

Good to know:

- Every flight needs a fresh simulator: run `./run.sh` again before the next `./fly.sh`,
  then connect Mission Planner again.
- After "mission complete" the plane flies home and circles there. `docker rm -f ardu-sim`
  stops the simulator.
- The build step prints two "byte-compiling is disabled" warnings. They are harmless.
- The mission is the block of constants at the top of
  `fw_path_planner/fw_path_planner/mission_node.py` (`GOAL_NE`, `NO_FLY_ZONES`, ...).
  Positions are metres north and east of the take-off point.

## 1. What is a ROS 2 package?

A package is the unit ROS 2 code is organised, built and shared in: a directory with a
`package.xml` at its top. Everything is found by package name:
`ros2 run <package> <executable>`, `from <package> import ...`,
`colcon build --packages-select <package>`.

This repo has one package, `fw_path_planner/`:

| File | What it is for |
|---|---|
| `package.xml` | The manifest: name, version, licence, the packages this one needs (`rclpy`, `ardupilot_msgs`, `geographic_msgs`) and its build type (`ament_python`). This file is what makes the directory a package. |
| `setup.py` | Install instructions for a Python package: which modules to install, and the entry point `mission = fw_path_planner.mission_node:main`. That line is why `ros2 run fw_path_planner mission` calls `main()` in `mission_node.py`. |
| `setup.cfg` | Puts the `mission` launcher in `lib/fw_path_planner/`, which is where `ros2 run` looks. |
| `resource/fw_path_planner` | An empty marker file. Installing it registers the package in the "ament index", the list behind `ros2 pkg list`. |
| `fw_path_planner/` | The Python code: `planner.py` (A*, no ROS in it) and `mission_node.py` (the node). |

The container also holds packages written by other people. `ardupilot_msgs` contains only
message and service definitions (`GlobalPosition.msg`, `ArmMotors.srv`, `ModeSwitch.srv`,
...). `ardupilot_sitl` wraps the simulator and its launch files. `micro_ros_agent` is the
bridge program. My package uses them by naming them in `package.xml` and importing them.

## 2. How does the code get compiled?

With `colcon build`, run in a *workspace*: a directory with packages under `src/`. colcon
finds every `package.xml`, orders the packages so each one is built after the ones it
depends on, and hands each to the build system its `build_type` names. Results go to
`install/`. `build/` holds intermediate files and `log/` the logs.

The container has two workspaces.

**`/root/ardu_ws`: ArduPilot's packages, built once by the `Dockerfile`.** This is the
real compiling. colcon printed:

```
Starting >>> ardupilot_msgs
Starting >>> micro_ros_agent
Finished <<< ardupilot_msgs [44.1s]
Finished <<< micro_ros_agent [1min 5s]
Starting >>> ardupilot_sitl
Finished <<< ardupilot_sitl [13min 12s]
Starting >>> ardupilot_dds_tests
Finished <<< ardupilot_dds_tests [2.33s]
Summary: 4 packages finished [14min 20s]
```

The order is the dependency order. `ardupilot_msgs` and `micro_ros_agent` do not need each
other, so they build at the same time. `ardupilot_sitl` waits for both, and
`ardupilot_dds_tests` waits for `ardupilot_sitl`.

- `ardupilot_msgs` (`ament_cmake`): CMake runs the ROS interface generators
  (`rosidl_generate_interfaces`), which turn every `.msg` and `.srv` file into C, C++ and
  Python source, then compiles the C and C++ with gcc into shared libraries
  (`libardupilot_msgs__*.so`). The Python class `ardupilot_msgs.msg.GlobalPosition` that
  my node imports is made here.
- `micro_ros_agent` (`ament_cmake`): ordinary C++, compiled with g++ and linked into an
  executable.
- `ardupilot_sitl` (`ament_cmake`): its CMake file calls ArduPilot's own build tool
  (`waf configure --board sitl --enable-DDS`, then `waf build`), which compiles the
  autopilot's C++ for the "sitl" board. The result is a normal Linux program,
  `install/ardupilot_sitl/bin/arduplane`, instead of firmware for a flight controller.
- `ardupilot_dds_tests` (`ament_python`): Python, so nothing to compile.

**`/root/proj_ws`: my package, built by `fly.sh` before every flight.** Python is not
compiled. For an `ament_python` package "build" means install. setuptools copies the
modules to `install/fw_path_planner/lib/python3.10/site-packages/fw_path_planner/` and
generates the launcher `install/fw_path_planner/lib/fw_path_planner/mission`, a small
script that imports `fw_path_planner.mission_node` and calls `main()`.

**Sourcing.** A built workspace is invisible until its `install/setup.bash` is sourced.
That script adds the workspace to environment variables (`AMENT_PREFIX_PATH`,
`PYTHONPATH`, ...), which is how `ros2 run` finds the package and Python finds the
modules. `fly.sh` sources three layers, each on top of the last: `/opt/ros/humble` (ROS 2
itself), `/root/ardu_ws/install` (ArduPilot's packages), `/root/proj_ws/install` (mine).

## 3. How does a node work?

A node is one participant in a running ROS 2 system: a named object inside a process that
sends and receives data. Nodes never call each other directly. They share named channels:

- **Topic**: a stream of messages. Any node can publish to it and any node can subscribe.
- **Service**: one request, one response, like a function call to another node.

Nodes find each other automatically (DDS discovery). Two ends are connected when they use
the same name, the same message type and compatible quality-of-service settings. There is
no central server.

`mission_node.py` is one node, `fw_mission`. ArduPilot is another, `/ap`.

| In `mission_node.py` | What it does |
|---|---|
| `rclpy.init()` | Starts ROS 2 in this process. |
| `class MissionNode(Node)`, `super().__init__('fw_mission')` | Creates the node and names it. |
| `create_subscription(GeoPoseStamped, '/ap/geopose/filtered', self.on_geopose, qos)` | "Call `on_geopose` for every position message." ArduPilot sends about 30 a second. |
| `create_publisher(GlobalPosition, '/ap/cmd_gps_pose', 1)`, then `goal_pub.publish(goal)` | Sends a position goal. ArduPilot flies to it when in GUIDED mode. |
| `create_client(ArmMotors, '/ap/arm_motors')`, `create_client(ModeSwitch, '/ap/mode_switch')`, then `call_async(request)` | Sends a request (arm, change mode) and returns a future that completes when the response arrives. |
| `rclpy.spin_once(self, ...)` | **Spinning**: waits for incoming data and runs the matching callback. |

Two things to know:

1. **Callbacks only run while the node spins.** A node that sleeps receives nothing. So
   every wait in this node is `spin_for()`, a loop around `rclpy.spin_once()`, never
   `time.sleep()`. Most nodes call `rclpy.spin(node)` once and do all their work in
   callbacks and timers. This one spins in small steps so the mission reads top to bottom
   in `run()`.
2. **Quality of service has to match.** ArduPilot publishes its position "best effort"
   (nothing is re-sent). A subscription with the default "reliable" setting would be
   matched with nothing and receive nothing, without any error. So the subscription asks
   for best effort too.

Look at the running system while the simulator is up:

```bash
docker exec -it ardu-sim bash
source /opt/ros/humble/setup.bash && source /root/ardu_ws/install/setup.bash
ros2 node list        # /ap, plus /fw_mission during a flight
ros2 node info /ap    # its publishers, subscribers and services
ros2 topic echo /ap/geopose/filtered --qos-reliability best_effort --once
```

## In Bevy terms

| ROS 2 | Bevy |
|---|---|
| package | crate |
| `colcon build` in a workspace | `cargo build` in a workspace |
| node | an `App` (or one plugin's share of it) |
| callback | system |
| spinning (the executor) | the schedule runner |
| topic | events (`EventWriter` / `EventReader`), but between processes |
| launch file | `App::new().add_plugins(...)` |

## How the planner works

`planner.py` is A* on a 300 m grid with 8 neighbours per cell. A cell is blocked when it
is within the zone's radius plus 250 m of a zone centre. The cost is distance travelled
and the heuristic is the straight-line distance to the goal. Cells in a straight line are
dropped, so only the corners are sent to the aircraft. The grid is coarse on purpose:
every step is a leg the plane can fly comfortably (it circles a waypoint at an 80 m
radius), so the path needs no smoothing.

Try it without ROS:

```bash
python3 fw_path_planner/fw_path_planner/planner.py
```
