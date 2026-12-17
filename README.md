# MuJoCo for Godot

A Godot extension that brings the [MuJoCo](https://mujoco.org) physics simulator into the Godot editor: build a robot or mechanism out of nodes, or import one from an MJCF file, and simulate it with MuJoCo when the scene runs.

> **Work in progress.** This is an early, actively changing project. Node names, properties and saved scenes may change without notice, and large parts of MuJoCo are not covered yet. It is not ready to build other projects on.

![A robot arm with a gripper, a weight on a chain and a sprung platform holding three blocks](docs/images/workcell.png)

*The workcell demo (`project/demos/workcell.tscn`): an arm with five hinge joints and a sliding two-finger gripper, driven by a short script; a chain on ball joints; and loose blocks on a sprung platform.*

## Status (December 2026)

Works today:

- Building a model in the editor from `MujocoWorld`, `MujocoBody`, `MujocoGeom`, `MujocoJoint` and `MujocoInertial` nodes, and simulating it with MuJoCo when the scene runs.
- Default classes (`MujocoDefault`): values that geoms and joints share, as MJCF's `<default>`.
- Primitive shapes (plane, sphere, capsule, ellipsoid, cylinder, box) and mesh shapes from any Godot mesh; free, ball, slide and hinge joints; mocap bodies.
- A body's mass and inertia from its geoms, or given explicitly.
- Reading and driving the simulation from scripts: joint positions and velocities, applied forces, the whole state as arrays.
- Changing some properties (joint damping, stiffness and limits, geom friction) while the simulation runs, without restarting it.
- Importing MJCF files that use the features above, meshes from STL, OBJ and MSH files included, with a report of what was left out and a check against MuJoCo's own result.

Not yet:

- Actuators, sensors, sites, tendons and constraints.
- Any platform other than Linux x86_64 and Windows x86_64.

The order these are planned in is in [docs/roadmap.md](docs/roadmap.md).

MuJoCo simulates only the MuJoCo nodes. It does not replace Godot's own physics engine, and the two do not interact.

## Requirements

- Linux or Windows, x86_64
- [Godot](https://godotengine.org) 4.7 or newer
- A C++ compiler, Python 3 and [SCons](https://scons.org) (`python -m pip install scons`). On Windows the compiler is MSVC: Visual Studio 2022 or newer, or its Build Tools, with the C++ workload.
- On Windows, [Git for Windows](https://gitforwindows.org): the scripts below run in its Git Bash.
- MuJoCo 3.10.0, which a script downloads for you (below)

## Building

```sh
git clone --recursive https://github.com/joes-robots/godot-robotics.git
cd godot-robotics
scripts/fetch_mujoco.sh   # downloads MuJoCo into ./mujoco
scons                     # builds the extension into project/bin
```

On Windows, run these in Git Bash, and use `python -m SCons` if `scons` isn't on your PATH. MuJoCo's DLL is copied next to the extension in `project/bin/windows/`.

Then open the `project/` folder in Godot.

## Trying it

- **Run the demos.** Open a scene and run it (F6).
  - `demos/workcell.tscn` is the one pictured above. Its script, `demos/workcell.gd`, shows how to read and drive joints from code.
  - `demos/shapes.tscn` is the simplest: four shapes fall onto a floor and a pendulum swings behind them.
- **Build something.** Add a `MujocoWorld` node. Under it add a `MujocoBody`, and under that a `MujocoGeom` for its shape and a `MujocoJoint` to let it move (set the joint's type to Free for a loose object). A `MujocoGeom` placed directly under the world is fixed scenery, such as a floor.
- **Import a model.** Choose Project > Tools > Import MJCF... and pick an `.xml` file. `project/tests/models/arm.xml` is a small one that imports completely. The result is saved as an ordinary scene, and a window lists anything that was left out.

## Nodes

| Node | What it is |
|---|---|
| `MujocoWorld` | One MuJoCo model and its simulation. Holds the physics options and steps the simulation. |
| `MujocoBody` | A rigid body. Its transform is its pose relative to its parent body. |
| `MujocoGeom` | A shape on a body, for collision and mass. Draws itself. |
| `MujocoJoint` | What lets a body move relative to its parent. A body with no joint is fixed to its parent. |
| `MujocoDefault` | A default class: values that the geoms and joints using it take when they don't set their own. Classes nest. |
| `MujocoInertial` | A body's mass and inertia, given explicitly instead of worked out from its geoms. Its position is the center of mass. |

The node tree is the model: MuJoCo's model is rebuilt from it whenever its structure changes. The reasoning behind this and the other design decisions is in [docs/architecture.md](docs/architecture.md).

## Tests

```sh
GODOT=/path/to/godot scripts/run_tests.sh               # the test suite
GODOT=/path/to/godot scripts/survey_mjcf.sh <folder>    # import every MJCF in a folder and compare with MuJoCo
GODOT="$(scripts/fetch_godot.sh ~/godot)" scripts/run_tests.sh   # download the pinned Godot and use it
```

On Windows, point `GODOT` at the console build (`Godot_v4.7.2-stable_win64_console.exe`) so the output reaches the terminal, and write the path with forward slashes. `scripts/fetch_godot.sh` prints that path.

## How this project is developed

Most of the code here was written by an AI model (Anthropic's Claude) working under my direction. I make the design decisions, which are recorded with their reasoning in [docs/architecture.md](docs/architecture.md), and I review and try each piece as it lands.

Correctness is checked by an automated test suite and by comparing imported models against MuJoCo's own compiled result, field by field. If you find something wrong, please open an issue.

An earlier attempt at this project is kept under the tag `archive/first-pass`.

## License

The code in this repository is released under the MIT License; see [LICENSE.md](LICENSE.md).

MuJoCo is a separate project by Google DeepMind, licensed under Apache 2.0. It is not included in this repository; the build downloads it. A game exported with this extension ships MuJoCo's library, so it must also carry MuJoCo's license: the build copies it, and MuJoCo's third-party notices, next to the library as `mujoco_LICENSE.txt` and `mujoco_THIRD_PARTY_NOTICES.txt`, and Godot's export puts them beside the game. The extension is built on [godot-cpp](https://github.com/godotengine/godot-cpp), which is MIT licensed.
