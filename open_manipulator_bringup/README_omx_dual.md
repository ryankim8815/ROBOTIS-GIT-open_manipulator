# Dual OMX-AI (bimanual) bringup

Two OMX-AI kits (two OMX-L leaders, two OMX-F followers) run as one bimanual robot:
both followers share one `controller_manager` (100 Hz) and one robot description,
and both leaders share another. Joint, link and hardware resource names use the
`left_` / `right_` prefixes.

| Role | Launch | Namespace | Robot description | TF frames |
| --- | --- | --- | --- | --- |
| Followers (2x OMX-F) | `omx_dual_follower_ai.launch.py` | `/follower` | `urdf/omx_dual/omx_dual_follower.urdf.xacro` | `world`, `left_link0`, ... |
| Leaders (2x OMX-L) | `omx_dual_leader_ai.launch.py` | `/leader` | `urdf/omx_dual/omx_dual_leader.urdf.xacro` | `leader/world`, `leader/left_link0`, ... |
| Both, in order | `omx_dual_ai.launch.py` | both | both | both |

`omx_dual_ai.launch.py` follows the sequence of `omx_ai.launch.py`: start the followers,
move both follower arms to the initial pose, then start the leaders once both arms
have reached it.

## Ports

Each arm has its own OpenRB-150 board and TTL bus, so the motor IDs stay as in the
single-arm setup (followers 11 to 16, leaders 1 to 6). With real hardware every port
is required; there are no device-specific defaults. Stable names are recommended,
for example udev symlinks keyed by the board serial (`ATTRS{serial}`), or
`/dev/serial/by-id/...`. The launch files refuse to start when a port is missing or
when the left and right ports resolve to the same device.

**Left and right are seen from behind the arms**, looking in the direction they face
(+X): `left_` is the arm at +y. Seen from the front (facing the robots) this is the arm
on your right. Mixing this up still gives working teleoperation, because each leader
drives the follower on its own side, but the collision monitor then computes the wrong
geometry and does not stop the arms.

Check the assignment before relying on the collision monitor: with torque off, turn
the `left_` follower's base (joint 1) by hand towards the other arm. Its joint 1
position must **decrease** (negative rotation about +Z); for the `right_` follower it
must **increase**. If it is the other way round, swap the left and right ports of both
the followers and the leaders.

## Usage

Mock hardware (no robot needed):

```bash
ros2 launch open_manipulator_bringup omx_dual_ai.launch.py use_mock_hardware:=true
```

Real hardware:

```bash
ros2 launch open_manipulator_bringup omx_dual_ai.launch.py \
  follower_left_port:=/dev/omx_follower_left follower_right_port:=/dev/omx_follower_right \
  leader_left_port:=/dev/omx_leader_left leader_right_port:=/dev/omx_leader_right
```

Each role can also be started on its own, for example the followers with RViz:

```bash
ros2 launch open_manipulator_bringup omx_dual_follower_ai.launch.py \
  left_port:=/dev/omx_follower_left right_port:=/dev/omx_follower_right \
  init_position:=true start_rviz:=true
```

| Argument | Default | Description |
| --- | --- | --- |
| `left_port`, `right_port` | `''` | Serial ports (required unless `use_mock_hardware:=true`) |
| `use_mock_hardware` | `false` | Use `mock_components/GenericSystem` |
| `arm_spacing` | `$OMX_DUAL_ARM_SPACING`, else `0.40` | Distance in metres between the two `link0` origins |
| `mounting_file` | `''` | YAML with per-arm poses; overrides `arm_spacing` |
| `init_position` | `false` | Follower only: move both arms to the initial pose |
| `use_collision_monitor` | `true` | Follower only: run the inter-arm collision monitor |
| `start_rviz` | `false` | Show the model in RViz |

`omx_dual_ai.launch.py` takes `follower_left_port`, `follower_right_port`,
`leader_left_port`, `leader_right_port`, `use_mock_hardware`, `arm_spacing`,
`mounting_file` and `start_rviz`.

## Arm placement

By default both arms face +X at the same height, at y = +/- `arm_spacing` / 2.
Measure the distance between the same point on both bases (for example, the left
edge of each base) and pass it as `arm_spacing`, or set it once per machine with
`export OMX_DUAL_ARM_SPACING=<metres>`. The value actually used is printed at
startup.

If the arms are at different heights or angles, use a mounting file instead (see
`config/omx_dual_follower_ai/mounting.example.yaml`):

```yaml
left:  {xyz: [0.0,  0.20, 0.0], rpy: [0.0, 0.0, 0.0]}
right: {xyz: [0.0, -0.20, 0.0], rpy: [0.0, 0.0, 0.0]}
```

Placement only affects TF, RViz and anything that uses Cartesian poses; joint-space
teleoperation does not depend on it. Record it together with any dataset, because a
bimanual policy depends on the real relative pose of the arms.

## Topics

| Topic | Publisher | Subscriber |
| --- | --- | --- |
| `/leader/left/joint_trajectory` | `/leader/left_joint_trajectory_command_broadcaster` | `/follower/left_arm_controller` |
| `/leader/right/joint_trajectory` | `/leader/right_joint_trajectory_command_broadcaster` | `/follower/right_arm_controller` |
| `/follower/joint_states` | `/follower/joint_state_broadcaster` (12 joints) | |
| `/leader/joint_states` | `/leader/joint_state_broadcaster` (12 joints) | |

The leader broadcasters use `use_local_topics: true`; without it both would publish
on `/leader/joint_trajectory`. As in `omx_l_leader_ai.launch.py`, the gravity
compensation controllers are defined in the config but not spawned.

## Inter-arm collision monitor

Each arm can reach past the middle between the two bases, so the followers can hit each
other. `omx_dual_follower_ai.launch.py` starts `/follower/collision_monitor`
(`omx_dual_collision_monitor`) unless `use_collision_monitor:=false`:

- It applies the leader joint states (the commands the followers will track; the joint
  names match) to the follower description, so it uses the real arm placement.
- Each arm is approximated by capsules defined in
  `config/omx_dual_follower_ai/collision_monitor.yaml`; the clearance is the smallest
  distance between a left and a right capsule.
- Below `margin` (0.06 m) it publishes `true` on `/collision_flag`. The leader
  `joint_trajectory_command_broadcaster`s then stop publishing and the followers hold
  their last pose. Move the leaders apart; the flag is released above
  `margin + hysteresis` (0.08 m). On the reference setup the followers stopped 0.058 m
  apart without contact. For tasks where the grippers must come closer (for example a
  handover), lower `margin` in the YAML and verify the stop distance at low speed first.
- `~/command_clearance` and `~/state_clearance` (std_msgs/Float64) report the clearance of
  the commanded and the measured follower pose.

Limits: it does not check self-collision of one arm or contact with the table or objects,
and it only stops leader teleoperation. Commands that do not come from the leader
broadcasters (for example a policy publishing on `/leader/<side>/joint_trajectory`) are
not stopped. The arm placement must match the real setup (`arm_spacing` /
`mounting_file`); a spacing larger than the real one delays detection.

## Notes

- Hardware endpoints are separated per arm:
  `/follower/{left,right}/dynamixel_hardware_interface/*` and `/leader/{left,right}/omx_l/*`.
- The collision monitor is a safety aid, not a guarantee. Start at low speed with a
  clear workspace and keep the followers' 12 V supplies within reach.
- Simulation (Gazebo) is not supported for the dual model yet.
