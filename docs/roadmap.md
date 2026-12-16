# Roadmap

What is done, and what comes next in order. Design decisions belong in [architecture.md](architecture.md) as each milestone lands; this file only says what each milestone covers and how we know it is finished.

*Rebuilt from the git history on 2026-12-15, after the original plan was lost. The order below was confirmed then.*

## Reference: the first pass

An earlier attempt, kept under the tag `archive/first-pass` (also the branch `mujoco-spec-foundation`), built many of the features below in Phases 1 to 3.7. Its design differs from the current one: it used a long-lived spec, and its names and attributes differ. So nothing is merged from it. It is read for how MuJoCo's API was used and which edge cases turned up, then rewritten to the current design. Each milestone names the phase and files to read.

## Done

| Milestone | What it covers |
|---|---|
| 1. World and options | `MujocoWorld`, table-driven physics options, the test runner and build. |
| 2. Bodies and geoms | `MujocoBody`, `MujocoGeom` (primitive shapes), a minimal free joint, stepping, pose sync, geom drawing, override storage. |
| 3. Joints and the runtime API | All four joint types and their attributes, per-element ids, joint and body state, applied forces, mocap bodies, live attributes, `compiled` and `stepped` signals, joint gizmos, class icons. |
| 3b. MJCF import and verification | `MujocoImporter`, `mujoco_name`, field-by-field comparison with MuJoCo's own compile, the editor's Import MJCF command, the Menagerie survey. |
| Demo | `demos/workcell.tscn`: a scripted arm with a gripper, a chain and a sprung platform. |

## Next

| # | Milestone | Covers | Read from the first pass | Finished when |
|---|---|---|---|---|
| 4 | Windows build | See below. | none | The extension builds, and the test suite and demos run, on Windows 11 x86_64. CI builds Windows too. |
| 5 | Inertia and meshes | Explicit body inertia (`<inertial>`: mass, centre of mass, inertia tensor). Mesh geoms, loading OBJ and STL. Importing both. | Phase 3.3 (inertia part) and 3.4: `mujoco_body.cpp`, `mujoco_geom.cpp`, `mujoco_importer.cpp` | The Menagerie survey is re-run and most of the 172 "imports but has no mass" failures now compile. The new baseline is recorded in architecture.md. |
| 6 | Default classes | `MujocoDefault` nodes. Elements pick a class and inherit its values. The importer keeps the file's classes instead of flattening them (replacing 3b decision 2). | Phase 3.1b: `mujoco_default.cpp`, the `mujoco_element.cpp` changes, and commit `9b5eb91` (import only the classes' own values) | Imported models keep their classes, and verification still matches. |
| 7 | Actuators | Motor, position and velocity actuators on joints. A control API (`ctrl`, per actuator and in bulk). Force and control limits. | Phase 2.2: `mujoco_actuator.cpp`. The force limits are from Phase 3.7. | The workcell demo drives its arm through actuators instead of setting joint state. |
| 8 | Sites and sensors | `MujocoSite`, plus a first set of sensors (joint position and velocity, touch, force and torque, frame position and orientation). Their values are read after stepping. | Phase 2.3: `mujoco_site.cpp`, `mujoco_sensor.cpp` | Sensor values match MuJoCo's. Contacts and sensors no longer lag one step behind (see milestone 3, "Up to date after a step"). |
| 9 | Tendons, constraints and contacts | Fixed and spatial tendons with wrapping. Equality constraints (connect, weld, joint, tendon). Contact exclusions and per-geom contact parameters. | Phase 3.3 (contact part), 3.6, 3.7: `mujoco_tendon.cpp`, `mujoco_equality.cpp`, `mujoco_contact_exclude.cpp` | The first pass's humanoid demo imports and matches. The survey is re-run. |

### Milestone 4 in detail

Today everything assumes Linux x86_64:

- `scripts/fetch_mujoco.sh` knows only the Linux archive and its checksum. Windows needs `mujoco-<version>-windows-x86_64.zip` and its checksum, unpacked with `unzip` (Git Bash) or a PowerShell equivalent.
- `SConstruct` installs `libmujoco.so.<version>`. On Windows it must link `mujoco.lib` and copy `mujoco.dll` next to the extension.
- `project/bin/mujoco_physics.gdextension` needs Windows entries in `[dependencies]` for `mujoco.dll`.
- `scripts/run_tests.sh` and `scripts/survey_mjcf.sh` must run from Git Bash, or get PowerShell equivalents.
- `.github/workflows/ci.yml` builds only Linux. Add a `windows-latest` entry.
- README: requirements and build steps for Windows.

## Later

- Other platforms: macOS and Linux arm64.
- Keeping simulation state across a recompile, matched by name (milestone 2, decision 1: "can be added later").
- More geom types (height fields, SDF), more sensor and actuator types, and plugins, as the survey shows a need.
