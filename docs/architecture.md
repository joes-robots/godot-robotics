# Architecture

Design decisions for the MuJoCo extension, in the order they were made. Each entry says what was chosen, what the alternative was, and why. Decisions marked *provisional* are due to be revisited at the milestone named.

## Fixed scope

- MuJoCo simulates only the MuJoCo node tree. Godot's own physics is left alone; there is no `PhysicsServer3D` backend.
- GDExtension built with godot-cpp `10.0.0-stable`, `api_version` 4.7. MuJoCo 3.10.0, pinned in `MUJOCO_VERSION`.

## Milestone 1: world node and options

| # | Decision | Chosen | Alternative | Why |
|---|----------|--------|-------------|-----|
| 1 | Name of the root node | `MujocoWorld` | `MujocoSpec` | The node owns the spec, the compiled model and the data, and will do the stepping. |
| 2 | Lifetime of the `mjSpec` | *Superseded by milestone 2's decision 1.* Originally long-lived: one spec for the node's life, edited in place, recompiled with `mj_recompile`. | Rebuild a fresh spec from the node tree on every compile. | Keeps state across edits. The cost is that child nodes must keep their spec elements in sync; that cost only appears once there are child nodes. |
| 3 | Where option values live | In the node's own fields, copied into the spec at compile time. | Directly in `spec->option`. | Works with either answer to decision 2. |
| 4 | How options are declared | One table of (name, type, default, field), served through `_get`, `_set` and `_get_property_list`. | One getter and setter per option. | Far less code, and the same pattern is needed later for elements with default classes. |
| 5 | When an option change takes effect | Written straight into the live `mjModel.opt`; no recompile. | Recompile on every change, or once per frame. | Options don't change the model's structure. |
| 6 | A failed compile | Keeps the last good model and data, prints the error, and exposes `is_compiled()` and `get_compile_error()`. | Remove the node from the tree. | A bad value in the editor must not make a node disappear. |
| 7 | An engine error (from `mj_step` and friends) | Deferred to milestone 2, when stepping exists. Plan: the log handler sets a flag, the world sees it after stepping, stops, and resets its data. | | Nothing steps yet. |
| 8 | Vector options (gravity, wind, magnetic) | Shown in Godot's convention and converted when written to MuJoCo, through one conversion header. | Store MuJoCo's values as they are. | The inspector should read like the rest of Godot. |

### How decision 6 is implemented

`MujocoWorld::compile()` builds the new model separately and only replaces the old one after a success, so a failed compile leaves the last good model untouched.

### How decisions 3, 4, 5 and 8 are implemented

- `MujocoWorld` holds one `mjOption options` field, in MuJoCo's own layout and conventions. That is the stored value of every option (decision 3).
- `src/mujoco_options.cpp` has the table: one row per option with its name, kind (real, int, enum, flags, vector) and byte offset inside `mjOption`. `MujocoWorld` forwards `_get`, `_set`, `_get_property_list`, `_property_can_revert` and `_property_get_revert` to it (decision 4). Defaults are read from `mj_defaultOption`, not written in the table.
- `compile()` copies `options` into `spec->option`. `_set` also copies it into `model->opt` when a model exists, so no recompile is needed (decision 5).
- Vector options are converted in the table's get and set, using `src/mujoco_convert.h` (decision 8). Because the stored value is MuJoCo's double-precision one, an option that is never touched keeps MuJoCo's exact default even though Godot's `Vector3` is single precision.

## Milestone 2: bodies and geoms

| # | Decision | Chosen | Alternative | Why |
|---|----------|--------|-------------|-----|
| 1 | Source of truth and spec lifetime (replaces milestone 1's decision 2) | The node tree is the source of truth. Every compile builds a fresh `mjSpec` by walking the tree; simulation state resets. | A long-lived spec kept in sync incrementally; or rebuild plus carrying state over by name. | Nothing to keep in sync, so editor operations (undo, duplicate, reparent) can't leave the spec stale. Carrying state over can be added later without changing this. |
| 2 | Element base class | `MujocoElement` (extends `Node3D`) shared by body, geom and later types. | Independent classes. | One place for finding the world, the MuJoCo name and recompile requests. |
| 3 | How elements get into the spec | Each element has a virtual `add_to_spec()`; the world calls it while walking the tree. | One function in the world with a branch per type. | A new element type touches only its own file. |
| 4 | Names in MuJoCo | The node's path relative to the world, e.g. `Arm/Hand`. | The node's own name; or a separate property. | Always unique, and maps a node straight to its MuJoCo id. To be revisited for import. |
| 5 | Transforms | A body's transform is its pose relative to its parent body. Plain `Node3D` nodes in between are allowed and folded in. MuJoCo's origin is the world node's origin. Scale is ignored with a warning. | | Matches MJCF, and allows grouping nodes. |
| 6 | Geoms | One `MujocoGeom` class with a shape enum; sizes in MuJoCo's own terms (half-extents, radius, half-length). | A class per shape; Godot-style full sizes. | Values match MJCF files and MuJoCo's documentation exactly. |
| 7 | Drawing geoms | A geom draws itself in the editor and the game, with a switch to turn that off. | Invisible geoms with user-supplied meshes. | Useful out of the box; the switch covers custom visuals. |
| 8 | Stepping and pose sync | In the world's `_physics_process`, only while the game runs, with an accumulator and a step cap. The world writes body transforms after stepping. `paused` property and `step()` method. | Each body reading its own pose. | One pass in one place. |
| 9 | Making something move | A minimal `MujocoJoint` (free type only) in this milestone; milestone 3 completes it. | A `free` checkbox on the body. | Mirrors MJCF's `<freejoint/>`. |
| 10 | Attribute storage | Table-driven from the start, recording which attributes were explicitly set. | Plain members now, retrofit for default classes later. | The retrofit touched every element in the first pass. |
| 11 | When structural changes recompile | Once per frame: changes set a flag and the world compiles at the end of the frame. | Immediately on each change. | Many changes in a frame cost one compile. |
| 12 | Engine errors | The log handler sets a flag; after stepping the world stops, reports once, and resets on the next reset or recompile. | | Stepping arrives in this milestone. |

### How decisions 1 to 5 and 11 are implemented

- `MujocoWorld::compile()` makes a new spec, calls `add_children_to_spec()` on itself, compiles, and on success replaces the spec, model and data together. On failure the previous three stay.
- `add_children_to_spec()` walks the tree depth first, carrying the current MuJoCo body and the transform accumulated since that body. A `MujocoElement` adds itself through `add_to_spec()` and returns the body its children belong to (or nullptr for "don't look at my children"). Any other node is looked through. A nested `MujocoWorld` is skipped: it is its own model.
- `MujocoElement` asks for a recompile when it enters or leaves the tree, is renamed or moved, or its children are reordered. `MujocoWorld::request_recompile()` queues one deferred `compile()` per frame.
- `MujocoWorld::to_mjcf()` writes the last compiled spec as MJCF. The tests read the model through it.

### How decisions 6 and 10 are implemented

- **Override storage (decision 10).** `MujocoElement` holds one `overrides` dictionary: attribute name to value, for the attributes explicitly set on that element. It is the only thing saved to scenes. Reading an attribute returns its override, or else its inherited value. Assigning null removes the override, which is also how the inspector's revert arrow works. "Set to the default's value" and "not set" are therefore different, as in MJCF.
- **Per element class:** a static table of `MujocoAttribute` rows (name, type, inspector hint), plus a `read` and a `write` function that move one attribute between a Godot value and the MuJoCo spec struct (`mjsGeom`). Inherited values come from `read` on a struct filled in by MuJoCo (`mjs_defaultGeom`), so they can't drift from the library. `add_to_spec` calls `write` for overridden attributes only.
- **Geom size (decision 6).** Half-sizes as in MuJoCo, laid out along Godot's axes: a box's y and z are swapped relative to MJCF. *The single `size` vector was later replaced by named fields; see milestone 3, "Naming and layout of attributes".*
- **Mass.** MuJoCo marks "no mass given" with NaN; the `mass` attribute shows that as -1.
- **Precision.** `Vector3` and `Color` are single precision in standard Godot builds, so sizes, friction and colors carry about 7 significant digits. Scalar attributes (density, mass) are doubles.

### How decisions 8, 9 and 12 are implemented

- **Stepping.** `MujocoWorld::_physics_process` adds the frame's duration to an accumulator and takes as many whole MuJoCo timesteps as fit, carrying the remainder over. At most 0.1 s is simulated per frame; beyond that the backlog is dropped. Nothing steps in the editor, while `paused`, before a model exists, or after an engine error. `step(n)` advances by hand regardless of `paused`; `reset()` returns to the initial state; `get_time()` is simulated time.
- **Pose sync.** After a successful compile the world looks up each `MujocoBody` node's id in the model by name and keeps the list. After stepping it sets each body node's global transform from MuJoCo's `xpos` and `xquat`, relative to the world node. Nodes are held by instance id, so a freed node is skipped.
- **Rest pose.** The model is built from where bodies were placed, not from where the simulation has moved them. A `MujocoBody` remembers its transform from before the simulation first moved it, and `get_spec_transform()` gives the world that. Moving a body yourself sets a new rest pose and recompiles. A move made by the simulation is flagged so it doesn't count as an edit.
- **Recompiling during play** therefore returns every body to its rest pose at time zero, as decision 1 says.
- **Joints.** `MujocoJoint` has one attribute, `type` (free, ball, slide, hinge; MuJoCo's default is hinge). Its node position is the joint's anchor.
- **Engine errors.** The log handler sets an atomic flag when MuJoCo reports an error. The world clears it before stepping and checks it after each step; if set, it stops stepping and says so once. `reset()` or a successful compile clears the stop.
- **Queued and direct compiles.** `request_recompile()` queues `compile_if_pending()`, which does nothing if `compile()` was called directly in the meantime.

### How decision 7 is implemented

- A `MujocoGeom` in the tree owns one internal `MeshInstance3D` child holding a Godot primitive mesh built from its shape and size (full sizes, so twice MuJoCo's half-sizes) and a material in its `rgba`. It is rebuilt whenever an attribute changes, through `MujocoElement::attributes_changed()`.
- Being internal, the child is not saved, not shown in the scene tree, and not seen by the world's tree walk.
- `draw_shape` (a plain property, default on) removes it. It is separate from `Node3D.visible`, which would also hide a geom's own children.
- An infinite plane is drawn 200 m across.
- **Selecting in the editor.** The editor tests clicks against gizmos, and only nodes belonging to the scene get gizmos, so the internal mesh can't be clicked. `MujocoGeomGizmoPlugin` (editor only, in `src/mujoco_editor_plugin.cpp`) gives each geom a gizmo whose collision triangles are its shape.
- **A geom with no `MujocoBody` above it** belongs to MuJoCo's world body: fixed scenery, as with a `<geom>` directly inside `<worldbody>` in MJCF.

## Milestone 3: joints and the runtime API

| # | Decision | Chosen | Alternative | Why |
|---|----------|--------|-------------|-----|
| 1 | Joint axis | An `axis` attribute in the joint node's own frame, so rotating the node rotates the axis. | Attribute only, ignoring node rotation; or node orientation only. | Reads like MJCF when the node is unrotated, and the rotate gizmo still works. |
| 2 | Angle units | Radians in scripts and saved scenes; the inspector shows degrees. The spec is compiled with `compiler.degree = 0`. | Degrees everywhere. | MuJoCo's runtime state is always radians. |
| 3 | Joint attributes | `type`, `axis`, `limited`, `range_lower`, `range_upper`, `ref`, `springref`, `stiffness`, `damping`, `armature`, `frictionloss`. Limits are a checkbox plus two numbers, grayed out until it is ticked. *Revised after trying it in the editor: a `range` of 0 to 0 read as "locked" when it meant "no limit".* | One `range` vector with no checkbox, limited when set. | Says what it does, and has no x/y labels. |
| 4 | Where state access lives | Methods on each node for single elements, plus bulk arrays on the world (`qpos`, `qvel`). Each element learns its model id after every compile. | World-only access by name. | Convenient per element, complete for whole-state use. |
| 5 | Joint state types | `joint_position` and `joint_velocity` are floats, for hinge and slide joints. (Not `position`: that is the node's own, the joint's anchor.) They show in the inspector, grayed out for ball and free joints. | One property whose type depends on the joint type. | The one-number case is nearly all scripted use. |
| 6 | Moving a body during play | Only a mocap body's move goes into the running simulation. Moving any other body, free-jointed ones included, places it: new rest pose, recompile. | Also teleporting free-jointed bodies without a recompile. | One rule: to drive a body from outside, make it mocap. |
| 7 | Mocap bodies | A `mocap` attribute on `MujocoBody`. | | MJCF's own mechanism for bodies driven from outside. |
| 8 | Applying forces | MuJoCo's semantics: `applied_force` and `applied_torque` persist until changed. | Godot-style per-frame `apply_force`. | Maps one-to-one onto `xfrc_applied` and `qfrc_applied`. |
| 9 | Attribute changes during play | Some attributes are "live" and write straight into the compiled model: joint `damping`, `stiffness`, `frictionloss`, `armature`, `range`; geom `friction`, `rgba`. Others recompile. | Every change recompiles. | Tuning while watching the result. |
| 10 | Signals | `compiled` and `stepped` on the world. | | Scripts that cache ids or sizes need the first. |
| 11 | Joint gizmo | Drawn in the editor at the anchor along the axis, clickable, and large enough not to be hidden inside geoms. | | Joints are otherwise invisible. |
| 12 | Class icons | One per node class. | | The classes are otherwise indistinguishable from `Node3D` in the scene tree. |

### Standing rule: attributes that don't apply are grayed out

An attribute that means nothing in the element's current state (a free joint's axis) stays in the inspector, grayed out (`PROPERTY_USAGE_READ_ONLY`). Its override is kept and is not written to the model, so switching back restores it. An element class implements this with `customize_attribute_property()`; an attribute whose value changes the outcome reports true from `changes_attribute_presentation()` so the inspector is rebuilt.

### Naming and layout of attributes (revised after trying it in the editor)

- **One meaning per field.** MJCF packs several meanings into one attribute (`size`, `friction`, `range`). In the inspector each meaning is its own named attribute: `radius`, `half_length`, `half_extents`, `plane_half_size`, `grid_spacing`; `friction_sliding`, `friction_torsional`, `friction_rolling`; `range_lower`, `range_upper`. `read` and `write` map them onto MuJoCo's packed fields.
- **Readable names where MJCF's are cryptic:** `color` for `rgba`.
- **Hidden or grayed out.** Attributes that are alternatives to one another (a geom's size fields) are hidden when they don't belong to the current shape. Attributes that are merely switched off (a free joint's axis, a range while `limited` is off) are grayed out. Either way the stored value is kept and not written to the model.
- **Geom size defaults** are ours, not MuJoCo's zero: radius 0.5, half-length 0.5, half-extents 0.5, an infinite plane with grid spacing 1. A new geom of any shape compiles as it is.
- **`limited` with an empty range** (lower not below upper) leaves the joint unlimited instead of failing the compile, since that is the state just after ticking the box.
- **A default joint is a hinge about the vertical axis** (MuJoCo's default). Gravity doesn't turn it; that is not a limit.

### Joint gizmo (decision 11)

`MujocoJointGizmoPlugin` draws each joint in the editor in its own frame: a hinge as an axis line with an arrowhead and a ring, a slide as a double-headed line, a ball as three rings, a free joint as three short lines. It is drawn on top of everything, and its length is 1.5 times the farthest reach of the geoms on the same body (at least 0.25 m), so geometry never hides it. The lines are also what a click is tested against.

### How decisions 4, 5 and 10 are implemented

- **Ids.** Each element class says what kind of MuJoCo object it is (`get_mujoco_type()`). After a successful compile the world looks every element up by name and gives it its id (`set_mujoco_id()`); -1 means "not in the model". An element that leaves the world drops its id. Scripts read it with `get_mujoco_id()`.
- **Access to the simulation.** `MujocoWorld::get_model()` and `get_data()` hand element classes the compiled model and its state. After writing state directly, a class calls `state_changed()`, which runs `mj_forward` and moves the body nodes.
- **Joint state.** `joint_position` and `joint_velocity` read and write the joint's entry in `qpos` and `qvel`. They are ordinary properties shown in the inspector and not saved; `_validate_property` greys them out on ball and free joints and in the editor, and shows a hinge's as degrees. Setting either takes effect at once.
- **Whole state.** `MujocoWorld.get_qpos()`, `set_qpos()`, `get_qvel()` and `set_qvel()` copy the arrays as they are, in MuJoCo's layout and coordinate convention. `MujocoJoint.get_qpos_address()` and `get_qvel_address()` say where a joint's entries start.
- **Signals.** `compiled` after each successful compile; `stepped` after the simulation has advanced and the nodes have moved, once per physics frame or per `step()` call.

### How decisions 6 to 8 are implemented

- **Mocap.** `mocap` is a `MujocoBody` attribute written to the spec. Whether a body in the running simulation is mocap is read from the compiled model (`body_mocapid`), not from the attribute.
- **Being moved.** `MujocoElement` calls the virtual `transform_changed_by_user()` when its node is moved by anything but the simulation; the default asks for a recompile. `MujocoBody` overrides it: a mocap body in a running game writes its pose, relative to the world node, into `mocap_pos` and `mocap_quat` and calls `state_changed()`; anything else sets a new rest pose and recompiles. A mocap body keeps its rest pose, so `reset()` puts it back.
- **Forces.** `MujocoBody.applied_force` and `applied_torque` are the body's six entries in `xfrc_applied`; `MujocoJoint.applied_force` is the joint's entry in `qfrc_applied`. They are state: shown in the inspector, not saved, grayed out in the editor, cleared by `reset()` and by recompiling.
- **Velocities.** `MujocoBody.get_linear_velocity()` and `get_angular_velocity()` use `mj_objectVelocity`.
- **Frames.** Forces, torques and velocities are in Godot's global coordinates. The simulation's frame is the world node's, so they are rotated by the world node's rotation on the way in and out.
- **Up to date after a step.** `mj_step` computes poses and velocities and then advances the state, leaving them one timestep behind. After each batch of steps the world calls `mj_kinematics`, `mj_comPos` and `mj_comVel`, so nodes and velocities match the state just reached. Contacts and sensor values are not refreshed this way and still describe the previous timestep.

### Class icons (decision 12)

`project/bin/icons/` holds one 16 by 16 SVG per node class, named after the class, in the color Godot uses for 3D nodes. The `[icons]` section of `mujoco_physics.gdextension` maps each class to its file.

### How decision 9 is implemented

- When an attribute changes, `MujocoElement::apply_attribute_change()` decides how it takes effect. In a running game, for an element that is in the compiled model, it offers the change to the class's `write_live()`. If that returns true the value has been written into the model and nothing else happens; otherwise, and always in the editor, it asks for a recompile.
- Live for joints: `damping`, `frictionloss`, `armature`, `stiffness`, `limited`, `range_lower`, `range_upper`. Live for geoms: the three friction values and `color`. Everything else rebuilds.
- `armature` is inertia, and MuJoCo derives constants from the model's inertia. `MujocoWorld::refresh_model_constants()` recomputes them with `mj_setConst`, setting the joint positions aside and restoring them, because that function puts the model into its reference pose.
- The override is stored in the node as usual, so the next rebuild produces the same model.
- `to_mjcf()` writes the spec of the last compile, so it does not show live changes made since.

### How decisions 1 to 3 are implemented

- `MujocoJoint::add_to_spec` writes overridden attributes that apply to the joint's type. The axis is then rotated by the node's rotation in its body and converted; it is left at MuJoCo's default when the node is unrotated and no axis is set.
- `range_lower`, `range_upper`, `ref` and `springref` get a degrees display hint on hinge and ball joints and none on slides, through `customize_attribute_property()`.
- `stiffness` and `damping` are entry 0 of MuJoCo's polynomial coefficient arrays, i.e. the ordinary constant values.

## Milestone 3b: MJCF import and verification

| # | Decision | Chosen | Alternative | Why |
|---|----------|--------|-------------|-----|
| 1 | What the importer reads from | The parsed spec for structure and names; the compiled model for numbers. | The parsed spec only. | MuJoCo resolves degrees, euler angles, `fromto`, frames and the rest, so the importer can't disagree with it. |
| 2 | Which values become overrides | Only those that differ from what the node would have anyway. Values from a default class in the file were imported as overrides until default classes existed (*replaced in milestone 6*). | Every value. | An imported tree looks like one built by hand. |
| 3 | Names | Elements gain an optional `mujoco_name` that replaces the node path. The importer sets it where the path would differ from the file's name. | Accept path names. | The compiled model keeps the file's names, for anything outside that refers to them. |
| 4 | What can't be represented | Skipped and reported, never approximated: element kinds with no node, unsupported geom shapes, unsupported attributes. | Stand-ins. | A stand-in makes a model look complete when it isn't. |
| 5 | How import is invoked | A `MujocoImporter` class usable from scripts, and an editor command (Project > Tools). | Script only; or a Godot import plugin. | Testable in the editor; an import plugin would discard edits on re-import. |
| 6 | What `verify()` compares | Every numeric field of the two compiled models, generically, plus joint positions after 200 steps. | A fixed list of fields. | Can't miss a field we forgot. |
| 7 | The report | A list of entries with a kind, an element name and a message; available as data and as text. | | Tests check the data; dialogs show the text. |

### How decisions 1 to 4 and 7 are implemented

- `MujocoImporter::build()` compiles the parsed spec, then walks the spec's body tree. For each body it imports its joints, then its geoms, then its child bodies. `mjs_getId()` gives each spec element's index in the compiled model, where the numbers are read.
- Attributes are set with `set_if_different()`: a value is stored only if it differs from what reading the attribute already gives.
- Density and mass are read from the spec, because the compiled model keeps mass per body, not per geom.
- Node names are the file's names made valid for Godot; unnamed elements are `Body`, `Geom`, `Joint` (numbered by Godot when repeated). Every node is owned by the world, so the world saves as a scene.
- The report counts whole element kinds that were skipped, names each skipped geom and each element with unsupported attributes, and (until milestone 6) noted flattened default classes.

### How decision 6 is implemented

- `mujoco_compare_models()` (in `src/mujoco_verify.cpp`) compares two compiled models. It uses MuJoCo's own lists of the model's fields (`MJMODEL_SIZES` and `MJMODEL_POINTERS` in `mjxmacro.h`), so every array is covered without naming any.
- Order: counts first (bodies, joints, geoms and so on), then options, then every array, then names, then the simulation. An array whose length differs between the models is not compared; the count that caused it is already reported.
- Numbers match if they agree to about six significant digits (1e-6, relative), since Godot's transforms and vectors are single precision. Quaternions are compared up to sign. Joint positions after 200 steps are compared more loosely (1e-4), because small differences grow as a simulation runs.
- Left out: names of elements the original didn't name, the collision bounding-volume trees (derived, and they reorder at the slightest difference), and memory sizes.
- `MujocoImporter.verify_file()` and `verify_string()` compile the original and compare it with a world's compiled model. They use fresh simulation data for both, so the world's own simulation is untouched.

### How decision 5 is implemented

- `MujocoEditorPlugin` adds Project > Tools > "Import MJCF...". It asks for a file anywhere on disk, imports it, verifies it (by putting the world in the scene tree for a moment, since a world compiles on entering the tree), saves it as a `.tscn`, opens that scene, and shows the report and the verification result.
- The scene is saved beside the MJCF file if that is inside the project, otherwise at the project's top level. An existing scene is never overwritten; `_2`, `_3` and so on are added to the name.

### Survey

`scripts/survey_mjcf.sh <folder> [--verbose]` imports every `.xml` under a folder and prints MATCH, DIFFER or FAILED for each, using `project/tools/mjcf_survey.gd`.

Baseline at the end of milestone 3b, on MuJoCo Menagerie (259 files): 13 match, 46 differ, 200 failed. Of the failures, 28 are files MuJoCo can't load on their own (parts of other models), and 172 import but do not compile: with mesh geoms and explicit `<inertial>` elements skipped, their moving bodies are left with no mass. Explicit inertials and meshes are therefore the next things real robot models need.

## Milestone 4: Windows build

| # | Decision | Chosen | Alternative | Why |
|---|----------|--------|-------------|-----|
| 1 | Compiler | MSVC. | MinGW or clang. | godot-cpp's default on Windows, and MuJoCo's Windows release ships an MSVC import library (`mujoco.lib`). |
| 2 | Scripts | The existing bash scripts gain a Windows case and run in Git Bash. | PowerShell twins of each script. | One copy of each script's logic. Git Bash has every tool they use, and GitHub's Windows runners have it too. |
| 3 | Godot for tests | `fetch_godot.sh` downloads the pinned Windows build and prints the path of its console executable. | Installed by hand. | The plain executable doesn't pass Godot's output to the terminal. CI needs the script anyway. |
| 4 | CI | A `windows-latest` x86_64 job that builds and runs the tests, as Linux does. | Build only. | Bugs that only show up when running on Windows are caught. |

### How it is implemented

- `fetch_mujoco.sh` unpacks the Windows zip (no top-level folder) and puts `mujoco.dll` in `mujoco/lib/` beside `mujoco.lib`. On Windows, both fetch scripts unpack zips with Python's `zipfile`, because newer Git for Windows releases have no `unzip`, and Python is already needed for SCons.
- `SConstruct` links `mujoco.lib` and copies `mujoco.dll` next to the extension in `project/bin/windows/`. Godot adds an extension's own folder to the DLL search path, as the `$ORIGIN` rpath does on Linux. Only the shared library is copied into the project, not MSVC's `.lib` and `.exp` files.
- `mujoco_physics.gdextension` lists `mujoco.dll` under `[dependencies]` for Windows x86_64, so exports include it. The Linux entries pointed at `res://bin/` instead of `res://bin/linux/`, where the build puts the library, and were corrected.
- `fetch_godot.sh` turns its folder argument into an absolute bash path, because bash can't run a program from a backslash path such as CI's `$RUNNER_TEMP`.
- The sources compiled under MSVC with no changes, and the test suite passed unchanged on Windows 11.
- **Engine class bindings under MSVC.** godot-cpp 10 fills its table of engine classes (used to wrap objects the engine hands to C++) from an inline static member in each class header. MSVC runs only some of those, leaving out even `Object`, `Resource` and `Mesh`, so an engine-created object (a mesh loaded from disk, the editor's main panel) arrived in C++ as null with "Cannot find instance binding callbacks". `register_engine_class_bindings()` in `src/register_types.cpp` adds the base classes and the classes the extension receives by hand; anything else falls back to its nearest registered parent. `run_tests.sh` fails if the editor run during the import step reports the error.

## Milestone 5: inertia and meshes

| # | Decision | Chosen | Alternative | Why |
|---|----------|--------|-------------|-----|
| 1 | Explicit inertia | A `MujocoInertial` node under the body: its position is the center of mass, its rotation the principal axes; `mass` and `inertia` (principal moments) are attributes. | Attributes on `MujocoBody`, as in the first pass and `RigidBody3D`. | Mirrors MJCF's `<inertial>`, and the center of mass can be seen and dragged. |
| 2 | Where a mesh geom's mesh comes from | Any Godot `Mesh` resource, in the node's frame, converted to MuJoCo's vertices and faces at compile time. | A mesh file path for MuJoCo to load. | Godot draws the same resource; any imported or built mesh works; exports need nothing extra. |
| 3 | Mesh asset settings | `mesh_inertia` and `max_hull_vertices` on the geom; geoms agreeing on mesh and settings share one asset. | A separate asset node. | MJCF keeps them on the asset, but a geom is where they are edited. |
| 4 | Saving imported meshes | Binary `.res` files in `<scene>_meshes/` beside the scene. | Embedded in the `.tscn`. | Robot meshes can be tens of MB; text scenes would be slow and noisy. |
| 5 | The frame of imported meshes | As MuJoCo compiled them: centered on the mesh's center of mass, on its principal axes. | The mesh file's own frame. | Rotating vertices back in single precision moved them by rounding, which changed the convex hull of a mesh with coplanar faces and so its contacts. |
| 6 | Verifying meshes | What simulation uses: meshes by name and counts, mesh geoms by where their vertices are, inertia as a tensor. | The generic field-by-field comparison. | Normals, texture coordinates, scale, declaration order and the choice of principal axes for a symmetric shape differ without changing behavior. |
| 7 | Moments on MuJoCo's limit | `inertia` is a `Vector3`; moments that rounding puts a hair past MuJoCo's A + B >= C (by at most a millionth) are lowered to the limit. | Three double-precision attributes. | One vector reads like `RigidBody3D`; only rounding is corrected, a real excess is still refused. |
| 8 | Scope | Also ellipsoid geoms, mesh inertia modes and `maxhullvert`. | Report them as skipped. | Small, and common in MuJoCo's own models. |

### How decisions 1 and 7 are implemented

- `MujocoInertial::add_to_spec` sets the body's `explicitinertial`, `mass`, `inertia`, `ipos` and `iquat`. A body uses its first inertial; one under the world, under another element, or second in a body is left out with a configuration warning, and the editor draws it gray.
- Mass and moments are always written, defaulting to 1 kg and 0.01 kg m^2, since MuJoCo's zero is refused for a moving body.
- Its id is its body's (`find_mujoco_id`, a new `MujocoElement` hook). Mass and moments are live: in a running game they are written into `body_mass` and `body_inertia`, then `refresh_model_constants()` recomputes what MuJoCo derives from them.
- `MujocoInertialGizmoPlugin` draws the equivalent inertia box (the uniform box with the same mass and moments) and a cross at the center of mass, on top of everything.

### How decisions 2 and 3 are implemented

- `MujocoGeom::mesh_to_mujoco` reads every triangle surface: positions are merged in the order they first appear, converted to MuJoCo's axes, and each triangle's winding turned from Godot's clockwise to MuJoCo's counterclockwise.
- `add_mesh_asset` looks for an asset already made from the same `Mesh` (tagged with a MuJoCo user value) with the same settings, or adds one named after the mesh, its file, or the geom.
- A mesh geom without a mesh, or whose mesh has no triangles, is left out with a configuration warning. The geom listens to its mesh's `changed` signal, so editing the resource rebuilds the model.
- Ellipsoids are drawn as a stretched sphere. Mesh geoms draw their mesh.

### How decisions 4 and 5 are implemented

- The importer adds a `MujocoInertial` for each body whose compiled inertia came from `<inertial>` (every body under `inertiafromgeom="false"`), from `body_ipos`, `body_iquat`, `body_mass` and `body_inertia`, so `fullinertia` arrives as principal moments and a rotated node.
- Each compiled mesh becomes one `ArrayMesh` (`get_mesh`), with MuJoCo's vertices first and in MuJoCo's order; corners whose normal differs get a copy after them, for shading. The geom node goes at the compiled geom frame.
- MuJoCo keeps an OBJ file's vertices that share a position, so converting a mesh back can't merge by position. The importer marks each `ArrayMesh` with metadata: how many vertices are MuJoCo's (`mujoco_vertex_count`) and which vertex each later one copies (`mujoco_shading_copy_of`). `mesh_to_mujoco` then gives MuJoCo exactly its own list. An unmarked mesh, or one edited out of the shape its marks describe, is merged by position as before.
- `save_meshes()` writes them and makes the geoms refer to the files; Import MJCF calls it before saving the scene.
- Reported: meshes no imported geom uses, a geom's `shellinertia`, the compiler's `inertiagrouprange`.

### How decision 6 is implemented

In `mujoco_compare_models`, before the field-by-field pass, some entries are compared as a whole. Where they agree, the original's numbers stand in for the import's in that pass, so only real differences are reported (see `mujoco_verify.h`):

- Bodies' inertia, as tensors: with two equal principal moments the axes aren't unique.
- Meshes, matched by name, by vertex and face counts: only those the original's mesh geoms use. A mesh nothing uses, or one only used to fit a primitive geom to (`type="capsule" mesh="..."`, which MuJoCo turns into a capsule but whose geom keeps a link to the mesh), doesn't affect the simulation; that link is ignored too, and the mesh totals (`nmesh`, `nmeshvert`...) aren't compared.
- Mesh geoms, by where their vertices are in the body.
- Not a primitive's unused size numbers: a file may give a cylinder three, and MuJoCo keeps the third, though it has no effect and the import has no place for it.
- Not the convex hull. The vertices, compared to within rounding, fix its shape; what they don't fix is whether qhull counts a point nearly coplanar with a hull face as a hull vertex, and re-centering a rebuilt mesh (MuJoCo moves it by about 1e-9) was enough to change that in 112 Menagerie files, by a few hull vertices out of hundreds. MuJoCo takes no hull from outside, so it can't be made exact. Behavior is still checked by simulating.

### A limit found: single precision and motion that is sensitive to it

Node transforms are single precision, so imported poses are rounded at about the seventh digit. Usually that is far inside the verification tolerance. But a motion that is sensitive to small differences, such as a body landing and tipping over an edge, can amplify it: a test cart with rotated principal axes and its center of mass off its base drifted 0.05 m from the original in 200 steps, while the same cart with its center of mass over its base matched. Verification reports such a model as differing in its simulation; that is a limit of single-precision transforms, not an error in the import.

### Survey

At the end of milestone 5, on MuJoCo Menagerie as cloned on 2026-12-15 (274 files; Windows): **16 match, 230 differ, 28 failed**. The same files before this milestone: 13, 48 and 213, of which 185 were imports whose moving bodies had no mass.

- All 28 failures are files MuJoCo can't load on its own (parts of other models). None is an import that doesn't compile.
- No differences in meshes, inertia or geom sizes remain.
- What keeps the rest from matching is what isn't imported yet: materials and geom groups (221 files), actuators (215), sites and keyframes (140), contact exclusions (130), textures (124) and lights (103).
- Five files differ in simulation, each with contact exclusions, equality constraints, tendons or `condim` left out. The simulation is only compared when both models have the same joints and actuators, so the files missing their actuators aren't simulated; actuators (milestone 7) will bring them into that check.

## Milestone 6: default classes

| # | Decision | Chosen | Alternative | Why |
|---|----------|--------|-------------|-----|
| 1 | Representation | `MujocoDefault` nodes under the world, nested to make the class tree; a top-level `main` is the root. A Geom and a Joint section in the inspector, `geom/density` to scripts. | Class resources (`.tres`) assigned like materials. | Mirrors MJCF's `<default>`, and keeps the model in one scene with its tree visible. |
| 2 | Which class an element uses | `default_class`, else the nearest enclosing body's `child_class`, else main. | Only an explicit class per element. | MJCF's own rule, which imports need. |
| 3 | Classes in the spec | Real MuJoCo classes, with every geom and joint created from its class, so `to_mjcf()` writes the `<default>` tree. | Resolve in Godot only and write flattened values. | Exported MJCF keeps its structure. The compiled model is the same either way. |
| 4 | A class value changed while the game runs | Each element inheriting it takes it as its own change: live where the attribute is live, else a rebuild. | Always rebuild. | Tuning a shared value shouldn't restart the simulation. |
| 5 | Where imported classes go | Directly under the world, main first with the file's other classes nested in it, as in the file. | A Defaults group node. | Matches the file. |

### How decisions 1 to 4 are implemented

- A `MujocoDefault` keeps one `MujocoGeom` and one `MujocoJoint` outside the scene tree as its sections; their overrides are the class's own values (saved as `{section: {attribute: value}}`). A section inherits from its class's parent class. A class shows every attribute (all shapes' size fields, every joint type's), since geoms and joints of any kind may use it.
- `MujocoElement::get_attribute` takes an override, else the first value found up the class chain (`get_class_value`), else the built-in. Classes are found by name through a cache in the world, rebuilt when classes change. A class's name is its node name or `class_name`, since MJCF class names often contain `/`.
- `compile()` writes classes before bodies: main's values into the spec's root class, the others with `mjs_addDefault` (which copies the parent class, so parents go first). Geoms and joints are created from their class, always explicitly: given none, MuJoCo takes the body's `childclass`, which an element's own `default_class` may differ from. Bodies write their `childclass` when the class exists.
- MuJoCo's MJCF writer never writes `class="main"`, so an element naming main inside a body with another `child_class` compiles right but loses that in `to_mjcf()`.
- A class value changed in a section reaches `MujocoWorld::class_value_changed`, which calls `inherited_value_changed` on every element whose class inherits from that class and which doesn't set the value itself.
- Attributes that don't apply to a joint's type (a free joint's range) get MuJoCo's built-in value in the spec, not a class's: they are left out of the model, and MJCF's `<freejoint>` takes nothing from classes. But `<joint type="free">` does take a class's range, so the original keeps it in either case; verification no longer compares joint fields that have no effect (a free joint's axis and range, a ball joint's axis and lower range, an unlimited joint's range, which the import leaves at MuJoCo's built-in while the file's class may have set it).

### How decision 5 is implemented

- MuJoCo offers no list of a spec's classes or of their nesting, but its MJCF writer writes the whole tree, so the importer reads names and nesting from that and values from `mjs_findDefault`.
- A class gets only what it changes from its parent, compared in MuJoCo's terms: main doesn't take MuJoCo's built-in geom size of 0, so a geom added to an imported scene compiles. Of the size fields only the class's own shape's are taken, since MuJoCo's one size array reads as every shape's. Joint angles are still in the file's units in a class, so they are converted by the class's own joint type.
- Bodies keep their `childclass`. An element names its class only where that differs from the class it would use anyway, and its values are compared with its class-resolved ones as before. A class value that can't be right for every element using it (a range shared by hinge and slide joints) is therefore corrected by the element storing its own, and the compiled model still matches.

### Survey

With classes imported instead of flattened, on the same 274 Menagerie files: **16 match, 230 differ, 28 failed**, as at the end of milestone 5, and every file that matched still does. No import fails to compile. The joint range differences that 14 files had are gone: they were ranges of free and unlimited joints, which have no effect and are no longer compared. Imported scenes now keep the files' classes: 440 class names across Menagerie, nested as in the files.

## Conventions

- Coordinates: Godot (x, y, z) is MuJoCo (x, -z, y). Godot is y-up, MuJoCo is z-up.
- Quaternions: the vector part converts like a vector; Godot orders components (x, y, z, w), MuJoCo (w, x, y, z).
- All conversions live in `src/mujoco_convert.h`.
