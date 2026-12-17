#!/usr/bin/env python
import os
import sys

from methods import print_error


libname = "MUJOCO-PHYSICS"
projectdir = "project"

localEnv = Environment(tools=["default"], PLATFORM="")

# Build profiles can be used to decrease compile times.
# You can either specify "disabled_classes", OR
# explicitly specify "enabled_classes" which disables all other classes.
# Modify the example file as needed and uncomment the line below or
# manually specify the build_profile parameter when running SCons.

# localEnv["build_profile"] = "build_profile.json"

customs = ["custom.py"]
customs = [os.path.abspath(path) for path in customs]

opts = Variables(customs, ARGUMENTS)
opts.Update(localEnv)

Help(opts.GenerateHelpText(localEnv))

env = localEnv.Clone()

if not (os.path.isdir("godot-cpp") and os.listdir("godot-cpp")):
    print_error("""godot-cpp is not available within this folder, as Git submodules haven't been initialized.
Run the following command to download godot-cpp:

    git submodule update --init --recursive""")
    sys.exit(1)

with open("MUJOCO_VERSION") as f:
    mujoco_version = f.read().strip()

if not os.path.isfile("mujoco/include/mujoco/mujoco.h"):
    print_error("""MuJoCo is not available within this folder.
Run the following command to download MuJoCo {}:

    scripts/fetch_mujoco.sh""".format(mujoco_version))
    sys.exit(1)

# api_version is the oldest Godot API the extension may use; keep it equal to
# compatibility_minimum in project/bin/mujoco_physics.gdextension.
env = SConscript("godot-cpp/SConstruct", {"env": env, "customs": customs, "api_version": "4.7"})

env.Append(CPPPATH=["src/"])
env.Append(CPPPATH=["mujoco/include"])
sources = Glob("src/*.cpp")

env.Append(LIBPATH=["mujoco/lib"])
env.Append(LIBS=["mujoco"])

if env["target"] in ["editor", "template_debug"]:
    try:
        doc_data = env.GodotCPPDocData("src/gen/doc_data.gen.cpp", source=Glob("doc_classes/*.xml"))
        sources.append(doc_data)
    except AttributeError:
        print("Not including class reference as we're targeting a pre-4.3 baseline.")

# .dev doesn't inhibit compatibility, so we don't need to key it.
# .universal just means "compatible with all relevant arches" so we don't need to key it.
suffix = env['suffix'].replace(".dev", "").replace(".universal", "")

lib_filename = "{}{}{}{}".format(env.subst('$SHLIBPREFIX'), libname, suffix, env.subst('$SHLIBSUFFIX'))

library = env.SharedLibrary(
    "bin/{}/{}".format(env['platform'], lib_filename),
    source=sources,
)

# With MSVC the library target also produces an import library and an export
# file; only the shared library itself belongs in the project.
library_file = [f for f in library if str(f).endswith(env.subst("$SHLIBSUFFIX"))]
copy = env.Install("{}/bin/{}/".format(projectdir, env["platform"]), library_file)
# MuJoCo's shared library goes beside the extension, where the extension finds it
# at load time. On Windows, mujoco.lib (the import library) is what is linked
# against, and mujoco.dll is what runs.
if env["platform"] == "windows":
    mujoco_shared = "mujoco/lib/mujoco.dll"
else:
    mujoco_shared = "mujoco/lib/libmujoco.so.{}".format(mujoco_version)
mujoco_install = env.Install("{}/bin/{}/".format(projectdir, env["platform"]), mujoco_shared)

# A game that ships MuJoCo's library must ship its license (Apache 2.0) too.
# They go beside the library under names that say whose they are; the
# .gdextension file lists them, so Godot's export copies them with it.
# (The notices file has a .txt extension in the Windows release only.)
mujoco_notices = "mujoco/THIRD_PARTY_NOTICES.txt" if os.path.isfile("mujoco/THIRD_PARTY_NOTICES.txt") else "mujoco/THIRD_PARTY_NOTICES"
mujoco_license_install = [
    env.InstallAs("{}/bin/{}/mujoco_LICENSE.txt".format(projectdir, env["platform"]), "mujoco/LICENSE"),
    env.InstallAs("{}/bin/{}/mujoco_THIRD_PARTY_NOTICES.txt".format(projectdir, env["platform"]), mujoco_notices),
]

default_args = [library, copy, mujoco_install, mujoco_license_install]
Default(*default_args)
