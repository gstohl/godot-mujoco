# godot-mujoco

**Full [MuJoCo](https://mujoco.org) physics inside Godot 4, as a native GDExtension.**

MuJoCo runs *in-engine* — there is **no bridge library** to call through and
**no manual MuJoCo install**. The MuJoCo runtime is downloaded and bundled
automatically by the build, and the extension is loaded directly by the engine.
It targets the **standard Godot build** (no .NET/Mono requirement) and exposes a
native `MjWorld` node usable from **GDScript** (and from C# via the engine's
`ClassDB` — see [Using from C#](#using-from-c)).

> Scope: **desktop first**, with **mobile compile proof**. Linux x86_64 / arm64,
> Windows and macOS (universal) are built in CI from official MuJoCo prebuilts. Android arm64 and
> iOS arm64 are cross-compiled from MuJoCo **source** in CI (no official mobile
> prebuilts exist). Device/emulator runtime is a follow-up — see
> [Mobile](#mobile-ios--android).

![Chaotic pendulum that gains a link every few seconds, simulated by MuJoCo inside Godot](docs/chaos_pendulum.gif)

*A chaotic pendulum that grows: it starts as a double pendulum and gains a link
every few seconds. MuJoCo integrates the dynamics entirely in-engine and
`MjVisual` draws the model. See [`ChaosPendulum.tscn`](demo/ChaosPendulum.tscn).*

![Visual debug overlay: contact points, force arrows, body frames and center of mass](docs/visual_debug.gif)

*Built-in visual debug (`MjDebugDraw`): contact points, contact-force arrows, body
frames, joint axes and center of mass. See [`VisualDebug.tscn`](demo/VisualDebug.tscn).*

![Every MuJoCo geom type drawn automatically by MjVisual](docs/visual.gif)

*Automatic visuals (`MjVisual`): an `MjWorld` plus an `MjVisual` child draws the
whole model, with no script. See [`Visual.tscn`](demo/Visual.tscn).*

## Highlights

- One native node, `MjWorld`, owns a full MuJoCo `mjModel` + `mjData`.
- Zero-step packaging: `cmake --build` fetches + bundles MuJoCo and resolves it
  via `$ORIGIN` / `@loader_path` — no `LD_LIBRARY_PATH` / `DYLD_LIBRARY_PATH` /
  `PATH` changes.
- Usable from GDScript (and C# via `ClassDB`); drop a node in a scene and
  simulate with zero code via the `auto_step` property.
- Batch state I/O, full body pose (position + orientation), sensors, and clock
  access for low-overhead per-tick integration.
- **Automatic visuals**: an `MjVisual` node generates Godot meshes for every
  geom (primitives, meshes, height fields, colours, textures) and moves them
  with the simulation, already converted from MuJoCo's Z-up to Godot's Y-up.
- Built-in **visual debug** overlay (`MjDebugDraw`): contact points, force
  arrows, body frames, joint axes and center of mass.

## Install (prebuilt)

You don't need a compiler to use the addon. Each
[release](https://github.com/gstohl/godot-mujoco/releases) has a `godot-mujoco-<version>.zip` with the extension
and the MuJoCo runtime prebuilt for every supported platform:

1. Download the zip from the latest release.
2. Extract it into your Godot project folder so that
   `addons/godot_mujoco/godot_mujoco.gdextension` exists.
3. Restart the editor. `MjWorld` and `MjDebugDraw` are now available.

The zip contains editor/debug and export/release builds for Linux x86_64 and
arm64, Windows x86_64, macOS (universal), Android arm64 and iOS arm64. The
mobile binaries are compile-proven only, see [Mobile](#mobile-ios--android).

On macOS the binaries are ad-hoc signed, not notarized. If you downloaded the
zip with a browser and macOS blocks the libraries, clear the quarantine flag:
`xattr -dr com.apple.quarantine addons/godot_mujoco`.

To build from source instead, read on.

## Requirements

- CMake ≥ 3.24 and a C++17 compiler (`g++` / `clang++` / MSVC).
- Network access on first configure (to fetch MuJoCo + godot-cpp).
- A standard Godot 4.7 binary to run the demo.

Nothing else — MuJoCo is fetched automatically.

## Build

```bash
cmake -S . -B build                 # editor / debug (default GODOTCPP_TARGET=template_debug)
cmake --build build -j
```

The build is optimized (`CMAKE_BUILD_TYPE=Release`) unless you choose otherwise;
pass `-DCMAKE_BUILD_TYPE=Debug` or `RelWithDebInfo` to debug the extension itself.

This will:

1. Download the pinned prebuilt **MuJoCo** release (default `4.1.0`) and verify
   its SHA-256. All shipped archives (Linux x86_64/aarch64, Windows x86_64) are
   pinned, and so is the macOS universal2 `.dmg`; fetching an unpinned archive
   fails unless `-DGMJ_ALLOW_UNVERIFIED=ON`.
2. Fetch and build **godot-cpp** (`godot-4.5-stable`, forward-compatible with
   Godot 4.6/4.7).
3. Build the extension and **stage everything** into a per-platform folder,
   `demo/addons/godot_mujoco/bin/<platform>/` (`linux-x86_64`, `linux-arm64`,
   `windows-x86_64`, `macos-universal`, `android-arm64`, `ios-arm64`):
   - `libgodot_mujoco.<platform>.<target>.<arch>.so|.dylib|.dll`
   - the MuJoCo runtime (`libmujoco.so.4.1.0`, etc.)

For an **exported game** you also need the release variant (the `.gdextension`
maps release feature tags to `*.template_release.*`):

```bash
cmake -S . -B build-release -DGODOTCPP_TARGET=template_release
cmake --build build-release -j
```

> On distros whose default `cc`/`c++` points at Clang and can't find `libstdc++`,
> configure with `-DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++`.

### Useful CMake options

- `-DMUJOCO_VERSION=4.1.0` — MuJoCo release to fetch.
- `-DGODOT_CPP_TAG=godot-4.5-stable` — godot-cpp tag to build against.
- `-DGODOTCPP_TARGET=template_debug|template_release` — build variant.
- `-DGMJ_ADDON_BIN=/path/to/bin` — where to stage the built binaries (a
  `<platform>/` subfolder is created inside it).
- `-DGMJ_MUJOCO_ROOT=/path/to/mujoco` — use a pre-extracted MuJoCo (a folder
  with `include/` and `lib/`) instead of fetching; an offline / custom-version
  escape hatch.
- `-DGMJ_ALLOW_UNVERIFIED=ON` — permit fetching an archive with no pinned hash.
- `-DGMJ_BUILD_MUJOCO_FROM_SOURCE=ON` — compile MuJoCo from the pinned source
  tarball (automatic on Android/iOS; useful to test that path on desktop).
- `-DGMJ_BUILD_CORE_SMOKE=ON` — build the standalone `gmj_core_smoke` executable
  (automatic on Android/iOS).

## Run

Visual demo (a MuJoCo-simulated pendulum driven every physics tick, drawn by `MjVisual`):

```bash
godot --path demo
```

![MuJoCo pendulum in Godot](docs/pendulum.gif)

Headless end-to-end proof (loads the model, steps the sim, prints joint state,
sensors and body pose, exits non-zero on failure — suitable for CI):

```bash
godot --headless --path demo res://HeadlessTest.tscn
```

Chaotic **pendulum** — a visual demo and a headless test. The visual demo starts
as a double pendulum and adds a link every few seconds (up to six, then it
starts over), rebuilding the model from generated MJCF and carrying the running
state across. The headless test shows sensitive dependence on initial conditions
(a 1e-5 rad perturbation diverges to O(1)), which also exercises multi-instance
isolation, and checks that a grown chain keeps its state:

```bash
godot --path demo res://ChaosPendulum.tscn              # visual
godot --headless --path demo res://ChaosPendulumTest.tscn  # numerical chaos test
```

Automatic visuals (`MjVisual`) — a scene with no script at all that draws one of
every geom type, plus a headless test of geom/site introspection, the Y-up
option and the generated nodes:

```bash
godot --path demo res://Visual.tscn                  # visual
godot --headless --path demo res://VisualTest.tscn   # numerical check
```

External forces (`xfrc_applied`) — a visual demo where keyboard input becomes a
world-frame force injected into the solver every tick, plus a headless test of
lift/fall/lateral/batch/error behavior:

```bash
godot --path demo res://ExternalForces.tscn                # arrow keys + SPACE
godot --headless --path demo res://ExternalForcesTest.tscn # numerical check
```

State save/restore, keyframes, mocap bodies and ray casting — a headless test
that replays a saved state bit-for-bit, drags a welded body with a mocap target
and checks ray hits, filters and error paths:

```bash
godot --headless --path demo res://StateMocapRayTest.tscn
```

## Using `MjWorld` from GDScript

```gdscript
var world := MjWorld.new()
add_child(world)
world.load_model("res://models/pendulum.xml")

var motor := world.actuator_id("hinge_motor")
world.set_ctrl(motor, 0.15)
world.step(10)                                  # advance 10 MuJoCo steps

var body := world.body_id("pendulum")
print(world.body_world_transform(body))         # full pose (Transform3D)
print(world.get_qpos())                         # PackedFloat64Array
print(world.get_sensordata())                   # all sensor readings
```

Or with **zero code**: add an `MjWorld` node, set its `model_path` and enable
`auto_step` in the inspector.

### `MjWorld` API

- Lifecycle: `load_model(path)`, `load_model_from_string(xml)`, `free_model()`,
  `is_ready()`, `reset()`, `step(n=1)`, `advance(delta)` (steps by `delta`
  seconds of real time, returns the number of steps taken), `forward()`
- Signals: `model_loaded`, `load_failed(error)`, `simulation_error(error)`
- Dimensions: `get_nq()`, `get_nv()`, `get_nu()`, `get_nbody()`, `get_njnt()`,
  `get_nsensor()`, `get_ngeom()`, `get_nsite()`, `get_nmesh()`
- Clock: `get_time()`, `get_timestep()`, `set_timestep(dt)`
- Lookup: `body_id/joint_id/actuator_id/sensor_id/geom_id/site_id(name)` and
  the matching `*_name(id)` accessors (plus `mesh_name(id)`)
- State: `get_ctrl(i)/set_ctrl(i,v)`, `get_qpos()/set_qpos()`,
  `get_qvel()/set_qvel()`, `get_ctrl_array()/set_ctrl_array()`
- External forces: `set_xfrc_applied(i, force, torque)` (world-frame Cartesian
  force + torque at the body's center of mass, applied on every step until
  changed or `reset()`), `get_xfrc_applied(i)`,
  `get_xfrc_applied_array()/set_xfrc_applied_array()` (6 values per body),
  `zero_xfrc_applied()`
- State snapshots: `get_state(sig)` → `PackedFloat64Array`,
  `set_state(state, sig)`, `get_state_size(sig)`. `sig` is a bitmask of
  `MjWorld.STATE_*` constants (mirroring `mjtState`) and defaults to
  `STATE_INTEGRATION`
- Keyframes: `get_nkey()`, `keyframe_id(name)`, `keyframe_name(id)`,
  `reset_to_keyframe(i)`, `save_keyframe(i)`
- Mocap bodies: `get_nmocap()`, `is_mocap_body(body)`,
  `set_mocap_position(body, pos)`, `set_mocap_quaternion(body, quat)`,
  `set_mocap_transform(body, xform)` and the matching getters
- Ray casting: `raycast(origin, direction, max_distance=0, include_static=true,
  exclude_body=-1, geom_groups=[])` → `Dictionary`
- Sensors: `get_sensordata()`, `get_sensor(sensor_index)`
- Kinematics: `body_world_position(i)` → `Vector3`,
  `body_world_quaternion(i)` → `Quaternion`, `body_world_transform(i)` →
  `Transform3D`; bulk `get_body_world_transforms()`,
  `get_geom_world_transforms()`, `get_site_world_transforms()` (one
  `Transform3D` per element, in a single call)
- Geoms: `geom_body(i)`, `geom_type(i)` (`MjWorld.GEOM_PLANE` … `GEOM_SDF`),
  `geom_size(i)` (MuJoCo's raw size triple), `geom_rgba(i)` (the colour MuJoCo
  would render, material included), `geom_group(i)`, `geom_mesh(i)`,
  `geom_local_transform(i)` (relative to its body), `geom_world_transform(i)`,
  `get_geom_info(i)` (all of it as a `Dictionary`)
- Sites: `site_body(i)`, `site_type(i)`, `site_size(i)`, `site_rgba(i)`,
  `site_group(i)`, `site_local_transform(i)`, `site_world_transform(i)`,
  `get_site_info(i)`
- Meshes: `get_mesh_arrays(mesh_id)` → surface arrays for
  `ArrayMesh.add_surface_from_arrays()`
- Diagnostics: `get_mujoco_version()`, `get_last_error()`,
  `get_last_vfs_files()` (files copied into MuJoCo's VFS on the last load)
- Debug: `get_ncon()` (active contacts), `get_kinetic_energy()`,
  `get_potential_energy()`, `get_warnings()`, `has_warnings()`,
  `get_debug_info()` (aggregate `Dictionary` snapshot)
- Visual debug: `get_contacts()`, `get_contact_positions()`,
  `get_contact_forces()`, `get_center_of_mass()`, `get_joint_anchor(i)`,
  `get_joint_axis(i)`, plus the `MjDebugDraw` overlay node
- Properties: `model_path` (setting it while the node is in-tree reloads),
  `auto_step` (`_physics_process` is enabled only when this is true),
  `steps_per_tick`, `real_time`, `time_scale`, `max_steps_per_tick` (see
  [Stepping modes](#stepping-modes)), `y_up` (see
  [Coordinate frames](#coordinate-frames))

`MjWorld` is a `Node3D`: place it anywhere in a scene and its children (an
`MjVisual`, for instance) move with it. Spatial getters are relative to the
`MjWorld` node.

> Getters never `push_error`. Call `is_ready()` first: dimension getters return
> `-1` when not ready; value getters return `0` / empty when not ready or out of
> range. Setters return `false`, set `last_error`, and `push_error` on failure.
> `free_model()` clears `last_error`.
>
> MuJoCo's fatal errors (engine errors it cannot continue from, such as its
> internal stack running out of memory or an unsupported combination of
> options) do not terminate the editor or game. The
> failing `step()` / `advance()` returns `false` / `-1`, `last_error` holds
> MuJoCo's message and `simulation_error(error)` is emitted. The interrupted
> call leaves the state half-updated, so the simulation is reset to the model's
> initial state, and `auto_step` turns itself off. `debug_fail_next_step()`
> raises one on demand so you can test your handling.
>
> MuJoCo is Z-up; Godot is Y-up. By default kinematics queries return raw MuJoCo
> world-frame values; set `y_up = true` to get them in Godot's frame instead
> (see [Coordinate frames](#coordinate-frames)). `mj_step` evaluates sensors before
> integrating, so call `forward()` if you need sensor/derived data consistent
> with the post-step state.

### Automatic visuals (`MjVisual`)

`MjVisual` draws the model for you. Make it a child of an `MjWorld` (or assign
its `world` property) and it generates one `Node3D` per body and one
`MeshInstance3D` per geom, then moves the body nodes every frame:

```gdscript
var world := MjWorld.new()
world.auto_step = true
add_child(world)
world.add_child(MjVisual.new())
world.load_model("res://models/shapes.xml")   # the visuals appear and move
```

The same thing works with no code: add an `MjWorld` node with a `model_path`
and `auto_step`, and an `MjVisual` node under it
([`Visual.tscn`](demo/Visual.tscn)).

- **Shapes**: plane, sphere, capsule, ellipsoid, cylinder, box, mesh and height
  field, sized from the model. Infinite planes are drawn `infinite_plane_size`
  metres to each side.
- **Looks**: geom `rgba` (translucent when alpha < 1), material colour,
  specular / shininess / emission, and 2D textures on planes, height fields and
  meshes with texture coordinates (the usual checker floor works).
- **Frame**: always Godot Y-up, whatever `MjWorld.y_up` is, in the `MjVisual`'s
  own space, so moving the node moves the drawn model.
- **Groups**: `visible_groups` is a bit mask of MuJoCo geom groups. Groups 0–2
  are on by default, as in MuJoCo's viewer, which hides collision-only geoms
  that models conventionally put in group 3. `show_sites` adds the sites.
- **Your own nodes**: `get_body_node(i)`, `get_geom_node(i)` and
  `get_site_node(i)` return the generated nodes, so you can hang a camera on a
  body or swap a geom's material. They are regenerated on every model load;
  connect to the `rebuilt` signal to re-attach.
- `rebuild()`, `clear()` and `sync()` are available for manual control.
  `sync()` only writes the bodies whose pose changed, so fixed and resting
  bodies are free; a body node you move yourself stays put until the simulation
  moves that body.

Not drawn yet: flex / skin deformables, cube and skybox textures, and the
model's lights and cameras. Nothing is generated inside the editor, because
`MjWorld` only loads its model when the scene runs.

### Coordinate frames

MuJoCo is Z-up and Godot is Y-up. `MjWorld.y_up` builds the conversion in:

```gdscript
world.y_up = true
node.transform = world.body_world_transform(body)   # already Godot's frame
world.set_xfrc_applied(body, Vector3(0, 20, 0))     # 20 N upward
```

With `y_up` on, every `Vector3`, `Quaternion` and `Transform3D` that crosses
the API is in Godot's frame: body / geom / site poses, mocap poses, rays and
their hits, contacts, center of mass, joint anchors and axes, mesh arrays, and
the `Vector3` forms of `xfrc_applied`. The mapping is `(x, y, z) → (x, z, −y)` applied as a full
change of coordinates, so an identity pose stays an identity and a body's local
+Z (MuJoCo "up") becomes its local +Y. Raw arrays (`qpos`, `qvel`,
`sensordata`, saved states and keyframes, the `*_array` forms of `xfrc_applied`) and `geom_size` /
`site_size` are never converted. `y_up` is off by default, so existing
projects keep the raw MuJoCo frame.

### Saving and restoring state

`get_state()` copies the simulation state into a flat array and `set_state()`
puts it back, so you can checkpoint, rewind, or reset an RL episode to an exact
state. The default signature, `STATE_INTEGRATION`, holds everything the
integrator depends on (time, `qpos`, `qvel`, activations, warm-start, controls,
applied forces, mocap poses, ...): restoring it and stepping again reproduces
the same trajectory exactly.

```gdscript
var snapshot := world.get_state()
world.step(500)
world.set_state(snapshot)          # back to the snapshot; runs forward() for you

# Only some components: OR the STATE_* constants together.
var sig := MjWorld.STATE_QPOS | MjWorld.STATE_QVEL
var pose := world.get_state(sig)
world.set_state(pose, sig)
```

The array must have exactly `get_state_size(sig)` values, and it is only
meaningful for the model it was taken from. Presets: `STATE_PHYSICS`,
`STATE_FULLPHYSICS`, `STATE_USER`, `STATE_INTEGRATION`.

**Keyframes** are named states stored in the model (`<keyframe><key name="home"
qpos="..."/></keyframe>`):

```gdscript
world.reset_to_keyframe(world.keyframe_id("home"))  # reset + load + forward()
world.save_keyframe(0)   # overwrite slot 0 with the current state
```

`save_keyframe` can only overwrite slots the model already declares, and the
change lives in memory until the model is reloaded.

### Mocap bodies

A mocap body (`<body mocap="true">`) is a target you move from Godot; the solver
never moves it. Weld it to a dynamic body (`<equality><weld body1="target"
body2="hand"/></equality>`) to drag that body around with real constraint forces
— the usual way to do mouse dragging, VR hands or IK targets.

```gdscript
var target := world.body_id("target")
world.set_mocap_position(target, Vector3(0.4, 0.0, 0.8))
world.set_mocap_quaternion(target, Quaternion(Vector3(0, 0, 1), PI / 2))
# or both at once:
world.set_mocap_transform(target, Transform3D(Basis(), Vector3(0.4, 0.0, 0.8)))
```

These calls take the **body index** and raw MuJoCo world-frame (Z-up) values,
like the kinematics queries, or Godot Y-up values when `y_up` is on. The new pose takes effect on the next `step()` or
`forward()`. Quaternions are normalized for you; setters return `false` for a
body that is not a mocap body.

### Ray casting

`raycast()` intersects a ray with the model's geoms (`mj_ray`) and returns the
nearest hit, or an empty `Dictionary` on a miss:

```gdscript
var hit := world.raycast(Vector3(0, 0, 3), Vector3(0, 0, -1))
if not hit.is_empty():
    print(hit["distance"], hit["position"], hit["normal"])
    print(hit["geom_name"], hit["geom_id"], world.body_name(hit["body_id"]))
```

Optional arguments, in order: `max_distance` (`0` = unlimited),
`include_static` (`false` skips geoms fixed to the world, such as the floor),
`exclude_body` (a body index to ignore, e.g. the body the ray starts from) and
`geom_groups` (a `PackedInt32Array` of geom groups 0–5 to test; empty = all).
The ray uses the geom poses from the last `step()` / `forward()`, in the raw
MuJoCo world frame, or in Godot's Y-up frame when `y_up` is on (origin,
direction, hit position and normal). `direction` does not need to be
normalized.

Entries of `get_contacts()` also carry `geom1`, `geom2`, `body1` and `body2`
ids, so a contact can be tied back to the objects that touch.

### Debugging

`get_debug_info()` returns a snapshot you can log each frame:

```gdscript
print(world.get_debug_info())
# { "mujoco_version": "4.1.0", "time": 1.5, "timestep": 0.01,
#   "nq": 1, "nv": 1, "nu": 1, "nbody": 2, "njnt": 1, "nsensor": 2,
#   "ncon": 0, "energy": { "potential": 24.3, "kinetic": 902.5, "total": 926.8 },
#   "warnings": {  } }

if world.has_warnings():
	push_warning("MuJoCo warnings: %s" % world.get_warnings())
```

Energy is a handy correctness signal — a passive system should approximately
conserve `get_kinetic_energy() + get_potential_energy()`. `get_warnings()`
surfaces MuJoCo's solver warnings (e.g. `BADQACC`, `CONTACTFULL`) by name, and
`get_ncon()` reports the number of active contacts.

### Visual debug

`MjDebugDraw` is a drop-in overlay node that renders MuJoCo's debug geometry —
**contact points, contact-force arrows, body frames, joint axes and the center
of mass** — as lines on top of your scene:

```gdscript
var dbg := MjDebugDraw.new()
add_child(dbg)
dbg.world = world              # point it at your MjWorld
dbg.show_contact_forces = true # toggles: frames / joints / com / contacts / forces
```

The underlying geometry is also exposed directly: `get_contacts()` (each with
`pos`, world-space `normal`, `force`, and penetration `distance`),
`get_center_of_mass()`, `get_joint_anchor(i)` and `get_joint_axis(i)`.
`get_contacts()` builds a `Dictionary` per contact; when you only need the points
or forces every frame, `get_contact_positions()` and `get_contact_forces()`
return the same values, in the same order, as `PackedVector3Array`s at a fraction
of the cost. See
[`VisualDebug.tscn`](demo/VisualDebug.tscn) for a runnable example — falling
balls whose resting contact forces sum to their weight.

## Using from C#

`MjWorld` is registered engine-wide, so it is reachable from C# (`Godot.NET`)
projects through the engine's `ClassDB` — there is no generated managed type, so
you construct and call it dynamically:

```csharp
var world = (Node)ClassDB.Instantiate("MjWorld");
AddChild(world);
world.Call("load_model", "res://models/pendulum.xml");
world.Call("step", 10);
```

No P/Invoke and no separate bridge assembly. (A typed C# wrapper is not provided;
`new MjWorld()` won't compile because GDExtension classes aren't exposed as C#
types.)

## Project layout

```
CMakeLists.txt                     # fetches MuJoCo + godot-cpp, builds + bundles
cmake/godot_mujoco.gdextension.in  # manifest template (SONAME from MUJOCO_VERSION)
src/                               # C++ GDExtension (MjWorld, MjVisual, registration)
demo/                              # standard Godot project (GDScript)
  addons/godot_mujoco/*.gdextension
  Main.tscn / HeadlessTest.tscn / ChaosPendulum.tscn / VisualDebug.tscn /
  ExternalForces.tscn / Visual.tscn / StateMocapRayTest.tscn
  models/                          # pendulum, double pendulum, contacts, shapes, mocap/ray, multi-file MJCF
scripts/                           # cloud setup, mobile builds, packaging, version pins
.github/workflows/                 # CI, release packaging, upstream version check
```

## MuJoCo feature coverage

This binding exposes a **complete runtime-control surface** — enough to load
models, step the simulation, read/write full state, query poses and sensors, and
debug — but it does **not** wrap all of MuJoCo's very large C API. The native
`libmujoco` runtime is fully present; only the Godot-facing wrappers are curated.

**Implemented**

- Model/data lifecycle, `step`, `forward`, `reset`, multi-instance isolation
- Signals (`model_loaded`, `load_failed`) and live `model_path` reload
- Dimensions + name↔id lookup (bodies, joints, actuators, sensors)
- Full state I/O: `qpos`, `qvel`, `ctrl` (scalar + batch)
- External forces: per-body world-frame force/torque (`xfrc_applied`, scalar +
  batch + clear) — the hook for coupling Godot-side logic into the solver
- State save/restore (`mj_getState` / `mj_setState`, any `mjtState` signature)
  and keyframes (`mj_resetDataKeyframe`, `mj_setKeyframe`)
- Mocap bodies: position / orientation / full transform
- Ray casting (`mj_ray`) with static, body and geom-group filters
- Kinematics: body position, orientation, full `Transform3D`, bulk
  all-body / all-geom / all-site transforms
- Model introspection: geoms and sites (type, size, colour, group, body, local
  and world pose) and mesh geometry
- Built-in Z-up → Y-up conversion (`y_up`), and `MjWorld` as a `Node3D`
- Automatic visuals: the `MjVisual` node
- Sensors: all sensor data + per-sensor slices
- Clock: time / timestep
- Debug: energy, solver warnings, aggregate snapshot
- Visual debug: contact points / normals / forces / geom + body ids, center
  of mass, joint axes, and the `MjDebugDraw` overlay

**Not yet wrapped** (native calls exist in `libmujoco`; wrappers can be added on
demand)

- Joint-space applied forces (`qfrc_applied`), actuator force introspection
- Jacobians and inverse dynamics (`mj_jac*`, `mj_inverse`)
- More model introspection (cameras, lights, masses, joint ranges, gears)
- Batched rays (`mj_multiRay`), geom distance queries (`mj_geomDistance`),
  option/flag configuration
- Model editing (`mjSpec`), plugins, deformables/flex
- On-screen MuJoCo rendering (`mjr_*`) — intentionally omitted; Godot renders

Adding a wrapper is typically a few lines in `src/mj_world.cpp` plus a
`ClassDB::bind_method` entry. Open an issue for the calls you need.

## Stepping modes

`auto_step` steps the simulation on every physics tick, in one of two modes:

- **Fixed count** (default): each tick runs exactly `steps_per_tick` steps.
  Simulated time per tick is `steps_per_tick * timestep`, so how fast the
  simulation runs depends on the model's timestep and the project's physics
  tick rate. Deterministic, and the right choice for training or tests.
- **Real time** (`real_time = true`): each tick runs as many steps as the
  elapsed time calls for, carrying the remainder over to the next tick, so one
  simulated second takes one real second whatever the timestep. `time_scale`
  speeds it up or slows it down (`0` pauses). When a tick would need more than
  `max_steps_per_tick` steps (default 256), it runs that many and drops the
  backlog, so a slow frame cannot snowball.

To drive real-time stepping yourself, leave `auto_step` off and call
`world.advance(delta)` from your own `_physics_process`.

## Loading models in exported games

`load_model()` reads through Godot's filesystem (`FileAccess`) and hands the
bytes to MuJoCo via its in-memory VFS, so `res://` models work in an **exported**
game, not just the editor. It parses the MJCF for `<include file>`, compiler
`meshdir` / `texturedir` / `assetdir`, and the `file` attributes of assets, and
copies only those into the VFS (skipping `.godot`, `addons/`, and binaries). A
model next to the rest of the project does **not** pull the whole tree into RAM.
Paths may point outside the model's folder (`../shared/arm.xml`,
`meshdir="../meshes"`). See [`demo/models/multifile/`](demo/models/multifile)
for an `<include>` + mesh example.

- For an exported game, add your `.xml`/`.mjcf` **and referenced assets** (meshes,
  textures, included files) to the export's non-resource filter so they're packed
  and readable by `FileAccess`.
- To load without any files, use `load_model_from_string(xml_text)`.

## Platforms

- **Linux x86_64** — built and tested in CI (debug + release, headless smoke).
- **Linux aarch64 / Windows x86_64** — official archives are checksum-pinned;
  CI builds both (arm64 also runs the headless smoke).
- **macOS (universal: arm64 + x86_64)** — built and smoke-tested in CI. The
  official release is a `.dmg`, so CMake downloads it (checksum-pinned) and
  `scripts/extract_mujoco_macos.sh` mounts it with `hdiutil` and unpacks
  `mujoco.framework`; a plain `cmake -S . -B build` just works. The build is
  universal by default (pass `-DCMAKE_OSX_ARCHITECTURES` to change that, but
  the `.gdextension` expects the `universal` file names). Requires macOS 11+.
- **Android arm64 / iOS arm64** — from-source cross-compile, proven in CI as
  binaries (see [Mobile](#mobile-ios--android)).

## Mobile (iOS / Android)

MuJoCo ships **no official mobile prebuilts**, so mobile builds compile the
simulation core **from source** (no viewer / OpenGL / GLFW) and link it into the
GDExtension. The `.gdextension` manifest already lists `android.*` and `ios.*`
library + `libmujoco` dependency entries.

What CI proves today (compile + linkage, not a phone/emulator run):

- **Android arm64-v8a** (`ubuntu-latest` + NDK r27c): `libgodot_mujoco.android.*.arm64.so`
  is AArch64, has an Android identification note, links **bionic** (`libc.so`,
  not glibc `libc.so.6`), `NEEDED`s `libmujoco`, and exports
  `godot_mujoco_library_init`. A standalone `gmj_core_smoke` executable is
  staged next to it.
- **iOS arm64** (`macos-latest` + Xcode): `libgodot_mujoco.ios.*` and
  `libmujoco` are arm64 **iphoneos** binaries (not macOS).

### Android (Linux or your Mac)

```bash
# Linux: the script downloads pinned NDK r27c if ANDROID_NDK is unset.
# macOS: install the NDK via Android Studio / sdkmanager, then:
#   export ANDROID_NDK=$HOME/Library/Android/sdk/ndk/<version>
bash scripts/build_android.sh
bash scripts/verify_android_binaries.sh
```

Runtime on a device or emulator (MuJoCo core only — no Godot):

```bash
adb push demo/addons/godot_mujoco/bin/android-arm64/gmj_core_smoke /data/local/tmp/
adb push demo/addons/godot_mujoco/bin/android-arm64/libmujoco.so /data/local/tmp/
adb push demo/addons/godot_mujoco/bin/android-arm64/libc++_shared.so /data/local/tmp/
adb shell "cd /data/local/tmp && LD_LIBRARY_PATH=. ./gmj_core_smoke"
# expect: CORE SMOKE: PASS
```

A full Godot Android **export** still needs the engine's Android export
templates and Gradle; that is not wired here.

### iOS (macOS + Xcode)

This Cloud Agent host is Linux, so iOS is proven on GitHub's `macos-latest`
runner. On your Mac:

```bash
bash scripts/build_ios.sh
bash scripts/verify_ios_binaries.sh
```

Requires the iPhoneOS SDK (`xcrun --sdk iphoneos --show-sdk-path`) and
**iOS 14+** (MuJoCo's thread pool uses `std::condition_variable` APIs that
Apple gated at 14.0). The extension is a `.dylib` plus `libmujoco.dylib`;
codesign / XCFramework packaging for an App Store export is still a follow-up.

## Releasing

[`.github/workflows/release.yml`](.github/workflows/release.yml) builds every
platform (debug + release variants), runs `scripts/package_addon.sh` to assemble
`godot-mujoco-<version>.zip` with `addons/godot_mujoco/` at its root, smoke-tests
that zip in a fresh project, and attaches it (plus a `.sha256`) to a GitHub
release.

```bash
git tag v0.1.0 && git push origin v0.1.0     # publishes the release
```

A tag containing a `-` (for example `v0.2.0-rc1`) is published as a
pre-release. Running the workflow by hand from the Actions tab builds the same
zip as a workflow artifact without publishing anything.

The zip layout is what the [Godot Asset Library](https://godotengine.org/asset-library/asset)
expects: submit the asset with the release zip's URL as a custom download, since
the repository itself does not contain the binaries.

To build a zip locally from whatever you have compiled:

```bash
GMJ_PACKAGE_PLATFORMS="linux-x86_64" bash scripts/package_addon.sh dev   # -> dist/
```

## Upgrading models to MuJoCo 4.0

The extension now bundles MuJoCo 4.1.0 (see [below](#upgrading-models-to-mujoco-41)
for what 4.1 changed on top of 4.0). The `MjWorld` API is unchanged, but
MuJoCo 4.0 itself dropped or changed a few MJCF features, so a model that loaded
under 3.x can fail to load (check `get_last_error()` / the `load_failed` signal)
or simulate differently:

| 3.x feature | Status in 4.0 | What to do |
| --- | --- | --- |
| `<composite>` element | Removed | Use a 1D `<flexcomp dim="1">` (`type="grid"` with `count` + `spacing`, `type="circle"` for loops, or `type="direct"` with `point`). Add `<edge equality="true"/>` to keep it inextensible. |
| `cable` plugin (`mujoco.elasticity.cable`) | Removed | Same `flexcomp`, with `<elasticity young="..." shear="..."/>` in place of the plugin's `bend` / `twist`, and `<pin id="..."/>` in place of `initial`. Use `integrator="discrete"`, `Euler` or `RK4`. |
| `<equality><flexvert>` | Removed | Use the flex `<edge equality="true"/>` constraint. |
| Tendon `sidesite` | New wrapping rule | Place side sites near the middle of the wrapped arc so endpoints never cross the ray opposite the side site. |
| `RK4` with ball / free joints | Now 4th-order accurate for orientations | No change needed; trajectories differ slightly from 3.x. |

Rods built from a 1D `flexcomp` also get per-edge twist joints, which changes
`nq` / `nv` and the `qpos` layout, so look bodies and joints up by name
(`body_id()`, `joint_id()`) rather than by index, and re-record any saved states.

None of the bundled demo models use these features. The full list, with
migration details, is in the
[MuJoCo changelog](https://mujoco.readthedocs.io/en/latest/changelog.html). To
stay on the old engine instead, build with `-DMUJOCO_VERSION=3.12.0` (desktop only); its
checksums are still pinned.

## Upgrading models to MuJoCo 4.1

Upstream reports that MuJoCo 4.1.0 steps roughly 1.4x faster on CPU on average (SIMD kernels plus
memory-layout work), with no change to the `MjWorld` API. A few engine changes
can affect existing models:

| 4.0 feature | Status in 4.1 | What to do |
| --- | --- | --- |
| `solmix` on `<geom>` / `<flex>` | Removed | Use the new global `fricmix` / `solmix` options, which control how contact parameters of the two geoms are combined. |
| Cables | Spring-damper is now pull-only | Slack cables no longer push or drag; re-tune models that relied on the old behaviour (see the changelog for the migration path). |
| Passive flex contacts with `condim` >= 3 | Now apply lagged Coulomb friction | Set `condim="1"` to restore frictionless behaviour. The 50-contacts-per-geom cap is also gone. |
| Capsule-box and plane-capsule / plane-cylinder contacts | Bug fixes | Contact points and trajectories can differ slightly from 4.0. |

None of the bundled demo models use the removed attributes. To stay on 4.0,
build with `-DMUJOCO_VERSION=4.0.1`; its checksums are still pinned.

## Keeping dependencies up to date

The three pinned versions (MuJoCo, Godot, godot-cpp) are the main thing to track.

- **In-repo check**: [`.github/workflows/check-upstream-versions.yml`](.github/workflows/check-upstream-versions.yml)
  runs weekly (and on demand) and opens/refreshes a tracking issue when a pin is
  behind. Run it locally any time with `bash scripts/check_upstream_versions.sh`.
- **Cursor Automation** (optional, for auto-bump PRs): Cursor has no native
  "upstream released" trigger, so create a **Scheduled** automation at
  [cursor.com/automations](https://cursor.com/automations) (or via the `/automate`
  skill), scoped to this repo + `main`, with the Pull Request tool enabled, e.g.:
  > "Run `bash scripts/check_upstream_versions.sh`. If any of MuJoCo, Godot, or
  > godot-cpp is behind, bump the pins (see the script's instructions), rebuild,
  > and open a PR. Do nothing if everything is current."
  For instant reaction instead of weekly polling, add a **Webhook** trigger to
  that automation and `POST` to it from the workflow above.

## Roadmap

Focused on being a solid MuJoCo integration for Godot:

- `MjVisual`: deformables (flex / skin), cube textures, and an in-editor
  preview of the model.
- Android/iOS **device runtime** (Godot export + `adb`/`xcrun` smoke on an
  emulator or phone). Compile proof is already in CI — see [Mobile](#mobile-ios--android).
