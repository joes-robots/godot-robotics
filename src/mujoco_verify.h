#pragma once

#include <godot_cpp/variant/array.hpp>
#include <mujoco/mujoco.h>

// Compares two compiled MuJoCo models and lists where they differ.
//
// Used to check an import: p_original is the model compiled from the MJCF
// file, p_other the one compiled from the imported node tree.
//
// Every numeric array in the model is compared, using MuJoCo's own list of its
// model's fields, so a field can't be forgotten. Then both models are
// simulated for p_steps timesteps from their initial state and the resulting
// joint positions are compared.
//
// A few things are compared as a whole first, because their numbers can
// differ while what they describe is the same; where they agree, the
// original's numbers stand in for the other's in the field-by-field pass:
//   - a body's inertia, as a tensor: when two principal moments are equal
//     (a symmetric body), the principal axes aren't unique;
//   - meshes, matched by name rather than by number (a model built from nodes
//     adds them in the order geoms use them), by their counts of vertices
//     and faces. Only those the original's mesh geoms use:
//     an unused mesh, or one only used to fit a primitive geom to, doesn't
//     affect the simulation (and the fitted geom's link to it is ignored);
//   - primitive geoms' size numbers that their shape doesn't use (a sphere's
//     second and third), which MJCF allows and MuJoCo keeps, but which have
//     no effect, are not compared;
//   - joint fields that have no effect (a free joint's axis and range, a
//     ball joint's axis and lower range, an unlimited joint's range) are not
//     compared;
//   - mesh geoms, by where their vertices are in their body. MuJoCo puts a
//     mesh geom at its mesh's principal axes, which a symmetric mesh doesn't
//     pin down, so its pose, size and bounding box can differ.
//
// Numbers are equal if they agree to about six significant digits: Godot
// stores node transforms and vectors in single precision, so an imported
// model can't match more closely than that.
//
// Not compared: names of elements the original left unnamed (ours always have
// one); the bounding-volume trees MuJoCo builds for collision detection, which
// are derived from the geoms and reorder themselves at the slightest
// difference; memory sizes; and of meshes, the normals and texture
// coordinates (only used for drawing), the scale (imported vertices are
// already scaled), the file path, and the convex hull and its polygons: the
// vertices, compared to within rounding, fix the hull's shape, but whether
// qhull counts a point nearly coplanar with a hull face as a hull vertex
// tips with rounding, and a rebuilt mesh is re-centered by about 1e-9.
//
// Returns one Dictionary per differing field:
//   field           the mjModel field, e.g. "geom_size"
//   message         what differs, in words
//   count           how many entries differ
//   max_difference  the largest difference found (0 for counts and names)
godot::Array mujoco_compare_models(const mjModel *p_original, const mjModel *p_other, int p_steps);
