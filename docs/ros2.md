# Fly the modules from ROS 2

ROS 2 (Robot Operating System 2) is the usual way for robot programs to exchange messages. A program is a *node*. Nodes send messages on named *topics*, and ask each other for something through *services*.

With `--task ros2`, the simulator is a node. Your nodes say where each module should go and when to dock. The controllers that turn this into rotor speeds stay in the simulator, as they stay on board of a real Crazyflie. Nothing else in the project needs ROS 2.

## Run the example

ROS 2 Jazzy runs on Ubuntu 24.04. The container holds it together with the simulator's packages (2.3 GB), so any Linux machine with Docker works:

```bash
docker build -f modular_uav/ros2/Dockerfile -t modular-uav-ros2:jazzy .
docker run --rm -it --user $(id -u):$(id -g) -v "$PWD":/repo modular-uav-ros2:jazzy \
    ros2 launch modular_uav/ros2/dock_pair.launch.py
```

The launch file starts the simulator with `scenarios/box/pair.yaml` and the example node, [`dock_pair.py`](../modular_uav/ros2/dock_pair.py). The node flies two modules to each other, docks them, hovers and lands. The simulator prints its self-checks, as in every run, and saves a replay in `results/ros2-full/`. To change a setting, add for example `flags:="--realism ideal --seed 1"`.

On Ubuntu 24.04 you can also do without the container: install the packages named in the [Dockerfile](../modular_uav/ros2/Dockerfile), and source `/opt/ros/jazzy/setup.bash`.

## Topics and services

Module *i* is called `cf<i>`: `cf0`, `cf1`, and so on, with the numbers of the module map that a run prints. The simulator publishes everything once per *tick*, 48 times per simulated second (`ros2_rate`).

**From the simulator**

| Topic | Type | Content | Frame, unit |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | Simulated time. Start your nodes with `use_sim_time:=true` | s |
| `/cf<i>/pose` | `geometry_msgs/PoseStamped` | Position and attitude of the centre of mass | `world`, m, quaternion x y z w |
| `/cf<i>/velocity` | `geometry_msgs/TwistStamped` | Velocity and angular velocity | both in `world`, m/s and rad/s |
| `/cf<i>/imu` | `sensor_msgs/Imu` | Gyroscope and accelerometer (IMU: inertial measurement unit), the latest sample. The accelerometer reads +9.81 on z at rest. The orientation field is not used | `cf<i>`, rad/s and m/s² |
| `/cf<i>/battery` | `sensor_msgs/BatteryState` | Voltage, and current, which is negative while the battery discharges | V, A |
| `/cf<i>/docked` | `std_msgs/Bool` | True while all connectors of the module are latched | |

**To the simulator**

| Name | Type | Content | Frame, unit |
|---|---|---|---|
| `/cf<i>/cmd_full_state` (topic) | `crazyflie_interfaces/FullState` | Setpoint: position, velocity, acceleration, and the yaw of the orientation. Roll, pitch and the angular velocity are ignored | `world`, m, m/s, m/s² |
| `/dock` (service) | `std_srvs/Trigger` | Latch all connectors now. The answer says whether it worked, and why not | |

Frames:

- `world` has x east, y north and z up. Its origin is on the ground, and the modules start around it.
- `cf<i>` is fixed to the module, with x forward, y left and z up.
- Units are SI, and yaw is 0 when the module faces x.

Pose and velocity are what the module believes: the onboard estimate under `realism: full`, the true state under `ideal`. Under `ideal` there is no sensor or battery model. The IMU then reports the true rates and the average acceleration over the last tick, and the battery fields are "not a number".

## Time

**Lockstep** is the default (`ros2_lockstep: true`). The simulator sends a tick and waits until every module has a setpoint that carries the time stamp of this tick. It then flies to the next one. The speed of your node does not matter, and a run repeats exactly.

**Free running** (`ros2_lockstep: false`) keeps pace with the wall clock and flies the latest setpoints, whatever their stamp, as a real drone would. Two runs differ slightly. If the computer is too slow for the models, simulated time falls behind.

In both modes:

- Between two ticks the modules hold their last setpoint. It is not extrapolated. The Crazyflie firmware does the same.
- The simulation starts when every module has its first setpoint. Until then the first tick is sent again every 0.5 s, because nodes need a moment to find each other.
- If a module gets no setpoint for 30 s of wall time (`ros2_timeout`), the run stops and names the module.

## Docking and landing

`/dock` succeeds if every pair of neighbours is within `snap_gap` (3 cm) of its docked position at that moment. If not, nothing happens, and you can ask again at a later tick. The structure is the one of the scenario file, and it docks facing x.

After docking, keep sending a setpoint to every module: its place in the structure, moved with it. The structure flies to the centre of mass of these setpoints and takes its heading from `cf0`. The setting `controller` decides how, as in `task: dock`. The hover self-check passes once the structure has stayed at its setpoint for one settling time, 2.6 s for Crazyflies ([dock.md](dev/dock.md#when-a-phase-is-over)), so let it hover for a few seconds.

To land, send setpoints that lead the structure to the ground. The motors stop once it rests there, and the run ends one second later.

## Write your own node

1. Subscribe to the poses, and wait until all modules have reported one with the same stamp.
2. Compute a setpoint for every module and publish it **with that stamp**.
3. To dock, call `/dock` and wait for the answer before you publish the setpoints of this tick. The docking then always happens at the same tick.

If the same tick arrives twice, answer it again. Start the simulator yourself with

```bash
python simulate.py --scenario scenarios/box/pair.yaml --task ros2
```

and your node next to it, in the same container (`docker exec`) or in another one. Two containers find each other if both run with `--network host --ipc host`.

## Real Crazyflies

[Crazyswarm2](https://imrclab.github.io/crazyswarm2/) flies real Crazyflies from ROS 2. The topics `pose`, `imu` and `cmd_full_state` have its names, types, frames and units, so the part of a node that uses them carries over. Three things differ:

- Its drones do not report in step, so a node cannot wait for equal stamps.
- Velocity and battery come in its own topics, `odom` and `status`.
- It has no docking service.

No node has flown on hardware yet.

## How it was checked

```bash
docker run --rm --user $(id -u):$(id -g) -v "$PWD":/repo modular-uav-ros2:jazzy \
    python -m pytest -s -p no:cacheprovider tests/test_ros2.py
```

One of these tests flies the example through ROS 2, and then the same plan directly in Python. The two flights are identical: every position, velocity, attitude, rate and rotor speed agrees to the last digit at each of the 480 control steps per second. The other tests need no ROS 2 and run with the normal test suite.

In lockstep, ROS 2 adds 0.15 to 0.35 s of computing per simulated second for two modules.
