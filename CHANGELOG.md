# Changelog

The version follows the protocol: `MAJOR.MINOR` are the `protocol_major` /
`protocol_minor` each side sends in `Hello`. Within one major version the
schema only grows (fields, union members and enum values are appended;
nothing is removed, reordered or retyped), so peers of different minor
versions work together. A new major version does not work with the previous
one.

## 3.2.0 (2026-12-16)

Additions only. Control plane: the PC side offers control items, the headset
draws each by its kind and sends requests, and the PC answers each one.

### Added

- Uplink `ControlRequest`: one operator request for a control item
  (`request_id`, `item`, `teleop_state`, and the value as `number`, `flag` or
  `choice`).
- Downlink `ControlCatalog`: the PC's control items (`ControlItem`), of kind
  `Readout`, `Command`, `Number`, `Toggle` or `Choice`.
- Downlink `ControlStatus`: the live state of every item
  (`ControlItemState`).
- Downlink `ControlResult`: exactly one answer per `ControlRequest`
  (`outcome`: `Accepted`, `Rejected`, `Failed`, `Busy`; the robot's `code`
  and `detail`).
- Enums `ControlKind`, `ControlPage`, `ControlTone`, `ControlHud`,
  `ControlOutcome`.

### Compatibility

- Each side sends the control records only to a peer whose `Hello` says 3.2
  or newer, so a 3.1 peer never receives one. A 3.2 headset with a 3.1 PC
  has no control items.

## 3.1.0 (2026-12-11)

Additions only.

### Added

- Uplink `OperatorState.preview`: live tracking for the retarget preview,
  never commanded to the robot.
- Downlink `RetargetPreview`: the robot pose the retargeting gives for
  `OperatorState.preview` (display only).
- Uplink `StreamControl`: which video streams the headset wants (`eyes`,
  default on; `head_rgb`, default off).
- Downlink `CalibrationUnavailable`: the reason (`NotConfigured`,
  `FileMissing`, `FileInvalid`, `NotReady`) and a free-text `detail` when the
  PC has no calibration to send.
- Downlink `Beacon`: announces a PC side on the LAN for discovery.
- `LinkStatus.dds_domain_id`, `dds_namespace`, `dds_interface`: the DDS
  settings of the PC process (-1 / empty = not reported).

### Compatibility

- A 3.0 peer ignores the new union members and fields.
- The headset sends `OperatorState.preview` only to a PC whose `Hello` says
  3.1 or newer.

## 3.0.0 (2026-12-10)

Breaking: protocol 3 replaces protocol 2, and the repository holds only the
schema and its generated bindings.

### Added

- Protocol 3 schema in three files: `vr_link_common.fbs`,
  `vr_link_uplink.fbs` (headset -> PC), `vr_link_downlink.fbs`
  (PC -> headset), with the C++ and Python bindings under `generated/`.
- `Hello` as the first record of every connection, carrying
  `protocol_major` / `protocol_minor`.
- Uplink: `OperatorState` (tracking, controller input, teleop control
  state), `CalibrationRequest`.
- Downlink: `State` (robot state, teleop feedback, link status),
  `VideoFrame` (`EyesStereo`, `HeadRgb`), `Calibration`.
- Framing magic `VRL3`.
- `scripts/generate.sh` pins `flatc` 25.12.19 and downloads the official
  release binary (sha256 checked) when no matching `flatc` is found.

### Removed

- Protocol 2 schema `vr_link.fbs` (`VRS1` uplink, `VRL2` downlink) and its
  bindings.
- The Python package `vr_link` (pose receiver, downlink sender, H.264
  encoder, DDS helpers, calibration tools) and its tests; the code moved to
  `igris_c_teleop`.
- The simulator shared-memory header `include/vr_link/vision_shm.h`.
- The pixi environment.

A consumer that still needs one of the removed parts stays on a pin before
3.0.0.
