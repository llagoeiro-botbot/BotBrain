<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="https://cdn.prod.website-files.com/672ed723fbdc1589fa127239/672ed83e9ab7d55f18a3c43f_BotBot%20Purple%20Logo%20(2)-p-500.png" alt="BotBot" width="180">
  </a>
</p>

# tb3_sim_pkg

**Simulated TurtleBot3 Interface Package**

`tb3_sim_pkg` bridges a TurtleBot3 **simulator** to the standardized BotBrain
interface (topics, services, frames), so the rest of the stack —
`bot_navigation`, `bot_localization`, `bot_state_machine`, `twist_mux`, the
dashboard — runs unchanged against the simulator instead of a real robot.

Select it with `robot_model: "tb3_sim"` in `robot_config.yaml`; `bot_bringup`
then loads `tb3_sim_pkg/launch/robot_interface.launch.py` automatically (same
`{robot_model}_pkg` convention used everywhere else). Set `simulation: true` so
the stack uses `/clock` and skips real-hardware launches.

## Nodes

Both are **lifecycle nodes**; their lifecycle is managed externally
(`bot_state_machine`). The launch file also ships an optional `auto_start`
argument + handlers (commented out) to configure+activate them standalone.

### `robot_read_node` — sensor + camera bridge (`tb3_sim_read.py`)

| Simulator topic | → Interface topic | Type |
|---|---|---|
| `/odom` | `odom` | `nav_msgs/Odometry` |
| `/joint_states` | `joint_states` | `sensor_msgs/JointState` |
| _(none)_ | `scan` | `sensor_msgs/LaserScan` |

This TurtleBot3 sim has **no native lidar** (`/scan` is not published); the `scan`
topic is produced downstream by `depthimage_to_laserscan` from the depth
cameras. The optional `/scan` bridge is auto-skipped when there is no namespace.

Frame ids (and joint names) are prefixed with the robot namespace. When a
namespace is set, the node also broadcasts the `odom → base_link` TF. It also
publishes a fixed **100% battery** on `battery` (`sensor_msgs/BatteryState`,
`battery_percentage`/`battery_voltage`/`battery_rate` params) since the sim has
no battery. Source topic names are parameters (`odom_topic`,
`joint_states_topic`) — override them if the simulator runs under its own
namespace.

> With **no** namespace (`robot_name: ""`) the simulator already publishes on
> the correct global topics/frames, so the same-named sensor bridges are skipped
> to avoid a self-subscription loop. Camera topics are always renamed, so they
> are bridged regardless.

The same node republishes each camera (`cameras` param, default
`['front', 'back']`) under the RealSense-style names the perception pipeline
(RTAB-Map + `depthimage_to_laserscan`) expects:

| Simulator topic | → Interface topic |
|---|---|
| `/<cam>_camera/image` | `<cam>_camera/color/image_raw` |
| `/<cam>_camera/camera_info` | `<cam>_camera/color/camera_info`, `<cam>_camera/depth/camera_info` |
| `/<cam>_camera/depth_image` | `<cam>_camera/aligned_depth_to_color/image_raw`, `<cam>_camera/depth/image_rect_raw` |

Camera subscriptions use best-effort QoS (match any sim publisher); publications
use reliable QoS so downstream consumers (RTAB-Map, `realsense_compressed_node`)
connect regardless of their own QoS.

### `robot_write_node` — command bridge (`tb3_sim_write.py`)

TurtleBot3 is a **differential-drive** robot — no quadruped modes (stand / sit /
lie down). The write node only forwards velocity and offers an emergency stop:

| Interface | Action |
|---|---|
| subscribes `cmd_vel_out` (twist_mux, `geometry_msgs/Twist`) | forwards it **as-is** to `/cmd_vel` (`geometry_msgs/Twist`) |
| service `emergency_stop` (`std_srvs/srv/SetBool`) | toggles motion block (publishes zero velocity) |
| publishes `robot_status` (`bot_custom_interfaces/msg/RobotStatus`) | emergency state |

Unlike the TurtleBot4 (which needs a `TwistStamped` on
`/diffdrive_controller/cmd`), the TurtleBot3 simulator subscribes to a plain
`geometry_msgs/Twist` on `/cmd_vel`, so the command is forwarded unchanged. The
output topic is a parameter (`cmd_vel_topic`, default `/cmd_vel`).

## Configuration files

Selecting `robot_model: "tb3_sim"` makes several packages look inside
`tb3_sim_pkg`:

| File | Read by | Notes |
|---|---|---|
| `config/nav2_params.yaml` | `bot_navigation` | TurtleBot3 octagonal footprint (~0.14 m), `enable_stamped_cmd_vel: false`, `cmd_vel` unstamped. Retune the footprint for burger (~0.105 m) vs waffle (~0.22 m). |
| `config/camera_config.yaml` | `bot_navigation`, `bot_localization` | non-empty `type` marks both cameras present (no RealSense driver runs in sim). |
| `maps/` | `bot_localization` (`rtab_manager`) | RTAB-Map database directory. |

### Robot description / TF

This package ships no URDF/xacro: the simulator publishes `/robot_description`
and the full TF tree. `simulation: true` makes `bot_bringup` skip
`bot_description` (no duplicate `robot_state_publisher`) and `bot_localization`
skip the RealSense driver launch. Ensure the simulator's TF frame ids match the
namespaced stack (`<prefix>base_link`, `<prefix>odom`, …).

## Usage

```bash
# robot_config.yaml:
#   robot_model: "tb3_sim"
#   robot_name: "robot1"      # namespace enables full bridging
#   simulation: true
ros2 launch tb3_sim_pkg robot_interface.launch.py
```

## Not included

* **video_stream** — the simulator provides the cameras directly (handled by the
  sensor + camera read node).
* **controller_commands / modes** — TurtleBot3 has no quadruped modes; joystick
  driving works through `cmd_vel_joy → twist_mux → /cmd_vel`.

---

<p align="center">Made with ❤️ in Brazil</p>
