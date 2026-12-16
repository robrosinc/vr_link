# vr_link

Wire contract of the link between the headset application (`vr_system`,
Unreal, C++) and the PC side (`igris_c_teleop`: real robot, MuJoCo, Isaac).
This repository holds the FlatBuffers schema and the bindings generated from
it, nothing else. Consumers reference it as a git submodule and use the
committed bindings under `generated/`; they never run `flatc` themselves.

```
schema/      vr_link_common.fbs, vr_link_uplink.fbs, vr_link_downlink.fbs
generated/   cpp/vr_link_{common,uplink,downlink}_generated.h
             python/vr_link_{uplink,downlink}_generated.py
scripts/     generate.sh (schema -> generated)
```

**3.0.0 (breaking):** protocol 3 on all three connections. The protocol 2
schema (`vr_link.fbs`, `VRS1` uplink and `VRL2` downlink) and its bindings
are removed. The Python package `vr_link` (pose receiver, downlink sender,
H.264 encoder, DDS helpers, calibration tools) moved to `igris_c_teleop`
(`source/igris_c_teleop/link`, `tools/`) and is no longer shipped here, and
neither is the simulator shared-memory header `include/vr_link/vision_shm.h`.
A consumer that still needs one of them stays on a pin before 3.0.0.

**3.1.0 (additions only, protocol 3.1):** retarget preview
(`OperatorState.preview`, `RetargetPreview`), stream requests from the headset
(`StreamControl` on 9100), a reason when the PC has no calibration
(`CalibrationUnavailable`), the PC's DDS settings in `LinkStatus`, and a
discovery beacon on UDP 9103 (`Beacon`). A 3.0 side and a 3.1 side work
together; see "Mixing 3.0 and 3.1".

**3.2.0 (additions only, protocol 3.2):** a control plane on the uplink
connection (9102), which becomes two-way: the PC offers control items
(`ControlCatalog`) with their live state (`ControlStatus`), the headset sends
`ControlRequest` and the PC answers each with a `ControlResult`. See
"Control plane". A 3.1 side and a 3.2 side work together; see "Mixing 3.1 and
3.2".

## Connections

The headset is the TCP client on all three.

| Port | Direction | Records |
|------|-----------|---------|
| 9102 | headset -> PC | `uplink.Packet`: `Hello`, then `OperatorState` at the tracking rate, and `ControlRequest` (3.2) once the PC's `Hello` on 9102 says 3.2 |
| 9102 | PC -> headset | `downlink.Packet`: `Hello`, `ControlCatalog`, then `ControlStatus` and `ControlResult` (3.2; only to a headset whose `Hello` says 3.2, nothing otherwise) |
| 9100 | PC -> headset | `downlink.Packet`: `Hello`, `Calibration` (once, when the PC has one), then `State` / `VideoFrame` / `RetargetPreview` |
| 9100 | headset -> PC | `uplink.Packet`: `Hello`, then `StreamControl` whenever a request changes (3.1; a 3.0 headset sends nothing) |
| 9101 | both | headset sends `uplink.Packet`: `Hello`, `CalibrationRequest`; PC answers `downlink.Packet`: `Hello`, then `Calibration` or `CalibrationUnavailable`, then closes |
| 9103 (UDP) | PC -> LAN broadcast | one framed `downlink.Packet` with a `Beacon` per datagram (3.1). No `Hello`: a datagram is not a connection |

## Framing

The same 8-byte prefix in both directions; a `.fbs` file cannot express it:

```
magic   u32 big-endian = 0x56524C33 ("VRL3")
length  u32 big-endian = size of the FlatBuffers payload in bytes
payload                = robros.vr.uplink.Packet (headset -> PC) or robros.vr.downlink.Packet (PC -> headset)
```

Both current implementations accept a downlink payload of at most 8 MiB
(`vr_system` `VrLink::DefaultMaxPayloadBytes`, `igris_c_teleop`
`DOWNLINK_MAX_PAYLOAD_BYTES`); `igris_c_teleop` accepts an uplink payload of
at most 64 KiB. On 9102 both directions keep a payload at most 64 KiB (3.2:
the control records the PC sends there included).

## Version rule

The first record each side sends on a new connection is a `Hello` with
`protocol_major`, `protocol_minor` and a free-text `sender` (logs and HUD,
never parsed). The current version is 3.2. A receiver that sees another
`protocol_major`, or a first record that is not a `Hello`, reports it visibly
and closes the connection. On 9100 a 3.0 headset sends nothing, so only the
headset can detect a mismatch there; a 3.1 headset sends its `Hello` on 9100
too. On 9102 the PC sends nothing to a headset older than 3.2, and a PC older
than 3.2 sends nothing at all, so there only the PC can detect a mismatch
unless both are 3.2.

Within one major version the schema only grows: fields are appended to
tables, union members and enum values are appended, nothing is removed,
reordered or retyped, and `protocol_minor` counts those additions. Old
readers skip unknown fields; new readers get the type defaults for fields an
old sender omits. `struct`s (`Pose`) are fixed-size and never change.
Anything else is a new `protocol_major`.

### Mixing 3.0 and 3.1

Both implementations ignore a union member they do not know.

| Addition | 3.1 sender, 3.0 receiver | 3.0 sender, 3.1 receiver |
|---|---|---|
| `OperatorState.preview` | The headset must not send it: the 3.0 PC drops a record without `tracking.body_joints` and logs a warning for each one. The headset reads the PC's version from the `Hello` on 9100 | no preview |
| `RetargetPreview` | ignored (never sent anyway: it answers `preview`) | none arrives |
| `StreamControl` and the headset's `Hello` on 9100 | the 3.0 PC reads and discards them; it streams what its start options say | no request: the PC uses the `StreamControl` defaults |
| `CalibrationUnavailable` | ignored; the reply then holds no `Calibration`, which the 3.0 headset reports as a failed request (as before) | the 3.0 PC closes without a reply (as before) |
| `LinkStatus.dds_*` | skipped | read as -1 / empty = not reported |
| `Beacon` | a 3.0 headset does not listen on 9103 | no beacon: the address is typed in |

### Mixing 3.1 and 3.2

The 3.2 additions live on 9102 only, and each side sends them only to a peer
that announced 3.2, so a 3.1 peer never receives one.

| Addition | 3.2 PC, 3.1 headset | 3.1 PC, 3.2 headset |
|---|---|---|
| PC -> headset on 9102 (`Hello`, `ControlCatalog`, `ControlStatus`, `ControlResult`) | the PC sends nothing: a 3.1 headset never reads 9102, and writing to it would fill the PC's socket buffer | nothing arrives on 9102: the headset has no control items and shows that the PC is too old |
| `ControlRequest` | never sent: the 3.1 headset has no control items | never sent: the headset sends requests only after the PC's `Hello` on 9102. A 3.1 PC would skip one as an unknown union member |

## Uplink (`vr_link_uplink.fbs`, headset -> PC)

`Packet { seq, time_ns, body }`. `seq` increases by one per packet the sender
builds on a connection; the sender may drop a packet it could not send in
time, so a gap means a packet dropped before the socket. `time_ns` is the
headset clock when the body was sampled (0 for `Hello` and
`CalibrationRequest`).

| Body | Content |
|---|---|
| `Hello` | see "Version rule" |
| `OperatorState` | one snapshot of the operator: `tracking`, `input`, `control`, and optionally `preview`, all of the same instant |
| `CalibrationRequest` | empty; asks for one `Calibration` on 9101 |
| `StreamControl` | 3.1, on 9100 only: `eyes` (default true), `head_rgb` (default false). Which video streams the headset wants. A level: the newest record applies, and every new connection starts from the defaults |
| `ControlRequest` | 3.2, on 9102 only: one operator request for a control item: `request_id`, `item`, `teleop_state`, and the value by the item's kind (`number`, `flag`, `choice`). See "Control plane" |

`OperatorState` always carries the full current state, never deltas or
events, so a receiver that keeps only the newest record loses nothing.

- `preview` (3.1, a second `Tracking`): the live `body_joints` and `head`
  for the retarget preview, in the same conventions as `tracking`; the hands
  are not used. The PC retargets it and answers with `RetargetPreview`; it is
  never commanded to the robot. `tracking` keeps its meaning next to it: null
  or without `body_joints` while the headset has nothing for the robot
  (Stopped), the frozen pose while Paused. Null when the headset shows no
  preview.

- `tracking.body_joints`: exactly 24 poses indexed by `robros.vr.BodyJoint`
  (the PICO body-tracking order: `Pelvis`, `LeftHip`, `RightHip`, `Spine1`,
  `LeftKnee`, `RightKnee`, `Spine2`, `LeftAnkle`, `RightAnkle`, `Spine3`,
  `LeftFoot`, `RightFoot`, `Neck`, `LeftCollar`, `RightCollar`, `Head`,
  `LeftShoulder`, `RightShoulder`, `LeftElbow`, `RightElbow`, `LeftWrist`,
  `RightWrist`, `LeftHand`, `RightHand`). The wire carries the sender's
  bone-frame orientation convention unchanged; the receiver applies its own
  per-joint adapter (`igris_c_teleop.uplink.joint_convention`).
- `tracking.head`: the raw HMD pose. No adapter is applied to it.
- `tracking.left_hand` / `right_hand` (`HandTracking`, null when the headset
  build has no hand tracking): `wrist` in the world frame and exactly 26
  `keypoints` in the OpenXR `XR_EXT_hand_tracking` joint order (`Palm`,
  `Wrist`, `Thumb_Metacarpal`, `Thumb_Proximal`, `Thumb_Distal`, `Thumb_Tip`,
  then for each of `Index` / `Middle` / `Ring` / `Little`: `Metacarpal`,
  `Proximal`, `Intermediate`, `Distal`, `Tip`), relative to the wrist
  keypoint and expressed in the wrist frame. When `tracked` is false the
  keypoints are stale and must not be acted on.
- `input.left` / `right` (`ControllerInput`): `trigger`, `grip`,
  `button_first` (right A, left X), `button_second` (right B, left Y),
  `button_thumbstick`, `thumbstick_x`, `thumbstick_y`, sent as levels (binary
  buttons as 0.0 / 1.0), and `tracked`: the XR runtime tracks that
  controller, i.e. the operator holds it.
- `control.teleop_state` (`Unknown, Stopped, Countdown, Resuming, Active,
  Paused`): the headset's control state at the time of the record. A level;
  the receiver detects the edge into `Resuming` (Start and Resume).
- `control.resume_id`: id of the current Start / Resume request. It changes
  each time the headset enters `Resuming`; 0 means none. See "Resume
  acknowledgement".
- `control.record_toggle_count`: recording toggle requests as a monotonic
  counter, not a pulse. The receiver seeds its last-seen value from the first
  record of a connection and applies `(new - last_seen) % 2` toggles on a
  change. The resulting state comes back in `LinkStatus.recording`.

Poses (`robros.vr.Pose`): position in meters, quaternion in wxyz order, in
the right-handed, Z-up, X-forward world frame of the PC side. The headset
converts from its native frame before sending. `valid` = the sender has a
measurement.

## Downlink (`vr_link_downlink.fbs`, PC -> headset)

`Packet { seq, wall_ns, sim_ns, body }`. `seq` increases by one per packet on
a connection. `wall_ns` is CLOCK_REALTIME of the frame or sample, `sim_ns`
the simulation time (0 on the real robot).

| Body | Content |
|---|---|
| `Hello` | see "Version rule" |
| `State` | one snapshot of the PC side: `robot` (`RobotState`), `feedback` (`TeleopFeedback`), `link` (`LinkStatus`). Sent right before the `EyesStereo` frame it belongs to (same `wall_ns` / `sim_ns`), and alone as a heartbeat when no frames are produced |
| `VideoFrame` | one H.264 Annex-B access unit of one stream: `stream` (`EyesStereo`, `HeadRgb`), `width`, `height`, `is_key`, `data`. `EyesStereo` is side by side with the left eye in the left half. Each stream is its own H.264 sequence; SPS/PPS repeat on every key frame |
| `Calibration` | per-eye `image_width` / `image_height` and `left` / `right` `CameraModel {fx fy cx cy k1 k2 k3 k4 r[9]}` |
| `RetargetPreview` | 3.1: the robot pose the retargeting gives for `OperatorState.preview`: `joints` (31 radians, robot joint order) and `base` (robot base in the world frame of the uplink poses). Display only |
| `CalibrationUnavailable` | 3.1, on 9101: `reason` (`Unknown, NotConfigured, FileMissing, FileInvalid, NotReady`) and a free-text `detail` (never parsed) instead of a `Calibration` |
| `Beacon` | 3.1, UDP 9103 only: `name` (host name of the PC), `source`, `downlink_port`, `calibration_port`, `uplink_port`. The receiver takes the address from the datagram |
| `ControlCatalog` | 3.2, on 9102 only: the PC's control items (`ControlItem`). See "Control plane" |
| `ControlStatus` | 3.2, on 9102 only: the live state of every item (`ControlItemState`) |
| `ControlResult` | 3.2, on 9102 only: the answer to one `ControlRequest` |

- `RobotState`: four groups, each with `*_valid` and `*_stamp_ns`:
  `body_actual`, `body_reference`, `hand_actual`, `hand_command`. An invalid
  group carries an empty vector and must be ignored. `base_pose` is the robot
  base in the world frame (`Pose.valid` false without an estimate).
- `TeleopFeedback`: `converging` (the reference is ramping from the robot's
  measured pose to the operator's), `arm_hold_left` / `arm_hold_right` (the
  producer holds that arm because the bare hand is not tracked),
  `converged_resume_id`.
- `LinkStatus`: `source` (`Unknown, Robot, MuJoCo, Isaac`, HUD label only)
  and `recording` (episode recording is active). 3.1: `dds_domain_id` (-1 =
  not reported), `dds_namespace` and `dds_interface` (empty = not reported /
  not pinned) of the sending process, because the headset is no DDS
  participant and cannot see them itself.

### Joint orders

- `body_*`: 31 radians in the robot joint order: `waist_yaw waist_roll
  waist_pitch`, left leg `hip_pitch hip_roll hip_yaw knee_pitch ankle_pitch
  ankle_roll`, right leg (same), left arm `shoulder_pitch shoulder_roll
  shoulder_yaw elbow_pitch wrist_yaw wrist_roll wrist_pitch`, right arm
  (same), `neck_yaw neck_pitch`. Indices: waist 0-2, legs 3-8 / 9-14, arms
  15-21 / 22-28, neck 29-30.
- `hand_*`: 12 normalized values (0 = open, 1 = closed) in motor-id order
  11..16 (right: thumb flexion, index, middle, ring, little, thumb CMC) then
  21..26 (left, same layout).

### Resume acknowledgement

The headset stays in `Resuming` until the PC side reports that the
convergence of this Start / Resume has finished, and only then switches to
`Active`. `TeleopFeedback.converging` alone cannot gate that switch (`false`
also means "request not seen yet" and "the ramp ended at once"), so the
request is identified: when the convergence run for a `Resuming` with
`resume_id` N ends while the headset is still `Resuming` with N, the PC side
sends `converged_resume_id` = N. The headset switches when the echo equals
its own id; any other value, including 0, keeps it in `Resuming`.

## Control plane (3.2, 9102)

The PC side owns a list of control items: robot readouts, robot commands and
its own settings. The headset draws each item by its kind and has no code per
item; item ids are opaque to it. All control records travel on the uplink
connection (9102): requests as `uplink.Packet`, the PC's records as
`downlink.Packet` (`wall_ns` = when the PC built the record, `sim_ns` = 0).

Order on a connection:

1. The headset sends its `Hello`, as before.
2. If that `Hello` says 3.2 or newer, the PC sends its own `Hello`, then a
   `ControlCatalog`, then a `ControlStatus`. To an older headset it sends
   nothing on 9102.
3. The PC sends a new `ControlStatus` when a state changes, a new
   `ControlCatalog` (whole) when the list changes, and one `ControlResult` for
   every `ControlRequest` it reads.
4. The headset sends a `ControlRequest` only after the PC's `Hello` and a
   catalog arrived on this connection.

Item kinds (`ControlItem.kind`):

| Kind | Headset | Request |
|---|---|---|
| `Readout` | shows `ControlItemState.text` with its `tone` (`Normal`, `Caution`, `Alarm`); a HUD chip as `hud` says (`Never`, `Always`, `WhenAlarm`) | none |
| `Command` | a button; the confirmation shows `label`, `description`, `notice`, drawn as a caution when `caution` | no value |
| `Number` | a value with - / + on the grid `min_value + k * step` up to `max_value` (both ends included), `decimals` digits, `unit` | `number`: the new value |
| `Toggle` | on / off | `flag`: the new state |
| `Choice` | one of `choices` | `choice`: the index |

A headset skips an item whose kind it does not know. `page` (`Robot`,
`Settings`) says where the menu draws the item; items are drawn in catalog
order under their `section` heading, sections in the order of their first
item. Display texts (`label`, `description`, `notice`, `unit`, `choices`,
`reason`, `text`, `detail`) are English free text, shown as sent and never
parsed.

`Command` with `after_resume`: CONFIRM closes the menu and resumes; the
headset sends the request only once it is `Active`, and drops it if it pauses
or loses the link before that.

`ControlStatus` is a level: every record carries every item, and the newest
replaces the previous one, so a sender may drop all but the newest unsent
`ControlStatus` and a receiver loses nothing by keeping only the newest. An
item without a state in the newest record has no value and is treated as
unavailable. `available` false: the PC refuses requests for that item now,
and `reason` says why. `valid`: the PC has a value. `age_ms`: age of the
value's source sample when the PC built the record (0 for a setting); the
headset adds the time since it received the record.

`ControlRequest` and `ControlResult` are events: neither side drops,
coalesces or resends one. `request_id` is unique on the connection and never
0. `teleop_state` is the headset's control state when the request left; the
PC's rules for an item may depend on it. The PC answers every request it reads
with exactly one `ControlResult` carrying the request's `request_id` and
`item`:

| `outcome` | Meaning |
|---|---|
| `Accepted` | carried out: the robot service answered success, or the value is in effect |
| `Rejected` | refused: unavailable now, out of range or off the grid, unknown item, or the robot said no |
| `Failed` | not carried out: no answer in time, a service or link error |
| `Busy` | a request to the same service is still running; this one is not queued |

`code` and `detail` are the robot's error code and message when it answered
(0 / empty otherwise). A request still unanswered when the connection ends is
lost: the headset reports it as failed and does not send it again.

### Calibration contract

`CameraModel` carries pinhole intrinsics in pixels of the per-eye image,
OpenCV **fisheye** coefficients `k1..k4`, and the `stereoRectify` rotation of
that eye (eye optical frame -> mid frame, 9 values, row-major). The headset's
screen shader always applies the fisheye model, so a simulated pinhole camera
is sent as the Taylor series of tan(theta) (`k = 1/3, 2/15, 17/315,
62/2835`), never as zeros; a camera rendered with the equidistant fisheye
model is sent its focal length in px/rad with `k = 0`.

## Code generation

The bindings are committed here and regenerated here only:

```bash
scripts/generate.sh
FLATC=/path/to/flatc scripts/generate.sh
```

`flatc` is the FlatBuffers compiler: it turns `schema/*.fbs` into the files
under `generated/`. It is needed only here and only when the schema changes;
this repository has no other tooling and no environment of its own (needs
`bash`, and for the download `curl`, `unzip`, `sha256sum`).

Only the pinned version is used (`FLATC_VERSION` in `scripts/generate.sh`,
currently 25.12.19). The script takes `$FLATC` when set and fails if that is
another version; else `flatc` on `PATH` when it is the pinned version; else
it downloads the official release binary (linux x86_64) once into
`${XDG_CACHE_HOME:-~/.cache}/vr_link` and checks it against `FLATC_SHA256`.

The reason for the pin: the generated C++ headers `static_assert` the exact
flatc version against the FlatBuffers runtime of the consumer, and
`vr_system` carries that runtime as a submodule at the same tag. A flatc bump
therefore changes `FLATC_VERSION` and `FLATC_SHA256` here and `vr_system`'s
runtime tag in the same change, and keeps the pip `flatbuffers` range of
`pyproject.toml` compatible.

- C++: one header per schema file; the uplink and downlink headers include
  the common one. `vr_system` adds `generated/cpp` to its include paths.
- Python: `vr_link_uplink_generated` and `vr_link_downlink_generated`, flat
  modules installed by `pyproject.toml` (`pip install -e <this repo>`, or a
  uv / pixi path source). Each contains the common types, because both
  schema files define `Message` and `Packet`.

## Changing the schema

1. Edit `schema/` following the growth rule above; raise `protocol_minor` in
   both implementations for an addition, `protocol_major` for anything else.
2. Run `scripts/generate.sh` and commit `schema/` and `generated/` in one
   commit, so pin = schema = bindings always agree.
3. Move the submodule pin in `vr_system` and `igris_c_teleop`. Both sides of
   a session must be built from pins with the same `protocol_major`.
