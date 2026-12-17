# vr_link

FlatBuffers schema of the link between the headset application (`vr_system`)
and the PC side (`igris_c_teleop`), and the C++ and Python bindings generated
from it. This repository holds nothing else: the code that sends and receives
these records lives in the two consumers. They reference this repository as a
git submodule and use the committed bindings under `generated/`; they never
run `flatc` themselves.

Current version: **3.2.0**, protocol 3.2 (the `protocol_major` /
`protocol_minor` each side sends in `Hello`). Changes per version:
[CHANGELOG.md](CHANGELOG.md).

```
schema/      vr_link_common.fbs, vr_link_uplink.fbs, vr_link_downlink.fbs
generated/   cpp/vr_link_{common,uplink,downlink}_generated.h
             python/vr_link_{uplink,downlink}_generated.py
scripts/     generate.sh (schema -> generated)
```

## Schema

Each direction has its own root table `Packet`, whose `body` is one member of
that direction's `Message` union. The `.fbs` files document every field.

### Common (`vr_link_common.fbs`)

| Type | Content |
|---|---|
| `Hello` | First record of every connection: `protocol_major`, `protocol_minor`, free-text `sender` |
| `Pose` | Position (m) and quaternion (wxyz) in the PC side's world frame (right-handed, Z-up, X-forward), and `valid` |
| `BodyJoint` | Index of the 24 body-tracking joints (PICO order) |
| `TeleopState` | The headset's teleop control state: `Unknown`, `Stopped`, `Countdown`, `Resuming`, `Active`, `Paused` |

### Uplink (`vr_link_uplink.fbs`, headset -> PC)

`Packet { seq, time_ns, body }`

| Message | Content |
|---|---|
| `Hello` | Protocol version of the headset |
| `OperatorState` | One snapshot of the operator: `tracking` (body joints, head, hand tracking), `input` (controllers), `control` (teleop state, resume id, recording toggle) and `preview` (tracking for the retarget preview) |
| `CalibrationRequest` | Asks for one `Calibration` |
| `StreamControl` | Which video streams the headset wants (`eyes`, `head_rgb`) |
| `ControlRequest` | One operator request for an item of the PC's `ControlCatalog` |

### Downlink (`vr_link_downlink.fbs`, PC -> headset)

`Packet { seq, wall_ns, sim_ns, body }`

| Message | Content |
|---|---|
| `Hello` | Protocol version of the PC side |
| `State` | One snapshot of the PC side: `robot` (joint states, base pose), `feedback` (convergence, arm hold, resume acknowledgement), `link` (source, recording, DDS settings) |
| `VideoFrame` | One H.264 access unit of a video stream (`EyesStereo`, `HeadRgb`) |
| `Calibration` | Per-eye camera models of the stereo camera (fisheye intrinsics, rectification) |
| `CalibrationUnavailable` | Why the PC has no calibration to send |
| `RetargetPreview` | The robot pose the retargeting gives for `OperatorState.preview` (display only) |
| `Beacon` | Announces a PC side on the LAN (discovery) |
| `ControlCatalog` | The PC's control items (`Readout`, `Command`, `Number`, `Toggle`, `Choice`) |
| `ControlStatus` | The live state of every control item |
| `ControlResult` | The answer to one `ControlRequest` |

## Using the bindings

- C++: add `generated/cpp` to the include paths and include
  `vr_link_uplink_generated.h` / `vr_link_downlink_generated.h`; both include
  `vr_link_common_generated.h`. The headers `static_assert` the FlatBuffers
  runtime version, so the consumer's runtime must match the pinned `flatc`
  (see below).
- Python: `pip install -e <path-to-this-repo>` (or a uv / pixi path source)
  installs the flat modules `vr_link_uplink_generated` and
  `vr_link_downlink_generated`. Each contains the common types, because both
  schema files define `Message` and `Packet`.

## Code generation

The bindings are committed here and regenerated here only, after a schema
change:

```bash
scripts/generate.sh
FLATC=/path/to/flatc scripts/generate.sh
```

`flatc` is the FlatBuffers compiler: it turns `schema/*.fbs` into the files
under `generated/`. The script needs `bash`, and for the download `curl`,
`unzip` and `sha256sum`; this repository has no other tooling and no
environment of its own.

Only the pinned version is used (`FLATC_VERSION` in `scripts/generate.sh`,
currently 25.12.19). The script takes `$FLATC` when set and fails if that is
another version; else `flatc` on `PATH` when it is the pinned version; else it
downloads the official release binary (linux x86_64) once into
`${XDG_CACHE_HOME:-~/.cache}/vr_link` and checks it against `FLATC_SHA256`.

`vr_system` carries the FlatBuffers C++ runtime as a submodule at the same
tag. A `flatc` bump therefore changes `FLATC_VERSION` and `FLATC_SHA256` here
and `vr_system`'s runtime tag in the same change, and keeps the pip
`flatbuffers` range in `pyproject.toml` compatible.

## Changing the schema

1. Edit `schema/`. Within one major version the schema only grows: fields
   are appended to tables, union members and enum values are appended, and
   nothing is removed, reordered or retyped. `struct`s (`Pose`) are
   fixed-size and never change. FlatBuffers identifies fields and union
   members by their position, so any other change makes peers of different
   minor versions misread each other and needs a new major version.
2. Run `scripts/generate.sh`.
3. Set the new version in `pyproject.toml` (minor for an addition, major
   otherwise) and add an entry to [CHANGELOG.md](CHANGELOG.md).
4. Commit `schema/`, `generated/`, `pyproject.toml` and `CHANGELOG.md` in one
   commit, so every pin has matching schema, bindings and version.
5. In `vr_system` and `igris_c_teleop`, raise the `protocol_minor` (or
   `protocol_major`) their `Hello` sends and move the submodule pin. Both
   sides of a session must be built from pins with the same
   `protocol_major`.
