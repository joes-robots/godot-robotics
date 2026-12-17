#include "mujoco_verify.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <type_traits>
#include <vector>

#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/variant.hpp>
#include <mujoco/mjxmacro.h>

using namespace godot;

namespace {

// Two numbers count as equal if they differ by less than this fraction of the
// larger one (or by less than this outright, for numbers smaller than 1).
const double TOLERANCE = 1e-6;
// The same, for joint positions after simulating. Small differences grow as a
// simulation runs, so this is looser.
const double TRAJECTORY_TOLERANCE = 1e-4;

bool close_enough(double p_a, double p_b, double p_tolerance)
{
    if (std::isnan(p_a) || std::isnan(p_b)) {
        return std::isnan(p_a) && std::isnan(p_b);
    }
    const double scale = std::fmax(1.0, std::fmax(std::fabs(p_a), std::fabs(p_b)));
    return std::fabs(p_a - p_b) <= p_tolerance * scale;
}

void add_difference(Array &r_differences, const String &p_field, const String &p_message, int64_t p_count, double p_max_difference)
{
    Dictionary entry;
    entry["field"] = p_field;
    entry["message"] = p_message;
    entry["count"] = p_count;
    entry["max_difference"] = p_max_difference;
    r_differences.push_back(entry);
}

// A number to three significant digits, for messages.
String short_number(double p_value)
{
    char text[32];
    std::snprintf(text, sizeof(text), "%.3g", p_value);
    return String(text);
}

bool starts_with(const char *p_text, const char *p_prefix)
{
    return std::strncmp(p_text, p_prefix, std::strlen(p_prefix)) == 0;
}

bool ends_with(const char *p_text, const char *p_suffix)
{
    const size_t length = std::strlen(p_text);
    const size_t suffix_length = std::strlen(p_suffix);
    return length >= suffix_length && std::strcmp(p_text + length - suffix_length, p_suffix) == 0;
}

// Fields left out of the entry-by-entry comparison; see the header for why.
// The mesh arrays are compared by compare_meshes instead.
bool is_skipped_field(const char *p_name)
{
    return starts_with(p_name, "name_") || std::strcmp(p_name, "names") == 0 || std::strcmp(p_name, "names_map") == 0
            || std::strcmp(p_name, "paths") == 0 || std::strstr(p_name, "bvh") != nullptr || starts_with(p_name, "oct_")
            || starts_with(p_name, "mesh_");
}

bool is_skipped_size(const char *p_name)
{
    // Meshes are compared one by one, by compare_meshes, instead of by their
    // totals: a mesh no mesh geom uses (one only used to fit a primitive geom
    // to, say) changes the totals without changing the simulation. Normals and
    // texture coordinates are only used for drawing.
    static const char *const skipped[] = { "nnames", "nnames_map", "npaths", "nbvh", "nbvhstatic", "nbvhdynamic",
        "noct", "narena", "nbuffer", "nmesh", "nmeshvert", "nmeshnormal", "nmeshtexcoord", "nmeshface", "nmeshgraph",
        "nmeshpoly", "nmeshpolyvert", "nmeshpolymap" };
    for (const char *name : skipped) {
        if (std::strcmp(p_name, name) == 0) {
            return true;
        }
    }
    return false;
}

// Compares one array field. p_count_a and p_count_b are the arrays' lengths;
// p_columns is how many numbers make up one entry (3 for a position, say).
template <typename T>
void compare_field(Array &r_differences, const char *p_name, const T *p_a, const T *p_b, size_t p_count_a, size_t p_count_b, int p_columns)
{
    if (is_skipped_field(p_name)) {
        return;
    }
    if (p_count_a != p_count_b) {
        // The models have different numbers of something; that is reported
        // once, among the sizes, not again for every array it affects.
        return;
    }

    // A rotation q and its negative -q are the same rotation.
    const bool is_quaternion = p_columns == 4 && ends_with(p_name, "quat");

    int64_t differing = 0;
    double max_difference = 0.0;
    for (size_t i = 0; i < p_count_a; i++) {
        if constexpr (std::is_floating_point_v<T>) {
            double a = p_a[i];
            double b = p_b[i];
            if (is_quaternion) {
                // Compare the whole quaternion both ways round and keep the better.
                const size_t row = i - i % 4;
                double same = 0.0, flipped = 0.0;
                for (int k = 0; k < 4; k++) {
                    same += std::fabs(double(p_a[row + k]) - double(p_b[row + k]));
                    flipped += std::fabs(double(p_a[row + k]) + double(p_b[row + k]));
                }
                if (flipped < same) {
                    b = -b;
                }
            }
            if (!close_enough(a, b, TOLERANCE)) {
                differing++;
                max_difference = std::fmax(max_difference, std::fabs(a - b));
            }
        } else {
            if (p_a[i] != p_b[i]) {
                differing++;
            }
        }
    }

    if (differing > 0) {
        String message = itos(differing) + String(" of ") + itos(int64_t(p_count_a)) + String(differing == 1 ? " values differs" : " values differ");
        if (max_difference > 0) {
            message += String(", by up to ") + short_number(max_difference);
        }
        add_difference(r_differences, p_name, message + String("."), differing, max_difference);
    }
}

// Names of one kind of element. An element the original left unnamed is not
// compared: in a model built from nodes, every element has a name.
void compare_names(Array &r_differences, const mjModel *p_a, const mjModel *p_b, int p_type, int p_count_a, int p_count_b, const char *p_field)
{
    if (p_count_a != p_count_b) {
        return;
    }
    int64_t differing = 0;
    String first;
    for (int i = 0; i < p_count_a; i++) {
        const char *a = mj_id2name(p_a, p_type, i);
        const char *b = mj_id2name(p_b, p_type, i);
        if (!a || !a[0]) {
            continue;
        }
        if (!b || std::strcmp(a, b) != 0) {
            if (differing == 0) {
                first = String("'") + String::utf8(a) + String("' is '") + String::utf8(b ? b : "") + String("'");
            }
            differing++;
        }
    }
    if (differing > 0) {
        add_difference(r_differences, p_field, itos(differing) + String(differing == 1 ? " name differs: " : " names differ, the first: ") + first + String("."), differing, 0.0);
    }
}

// ---- Entries compared in a way of their own ----
//
// Some entries can differ number by number while describing the same thing.
// Those are compared as a whole first, below. Where they agree, the original's
// numbers stand in for the other model's in the entry-by-entry comparison, so
// only real differences are reported there.

// Rows of the other model's arrays to use in place of its own, by field name.
struct Substitutes {
    std::map<std::string, std::vector<mjtNum>> reals;
    std::map<std::string, std::vector<int>> ints;

    // A copy of p_other's field, ready to have rows replaced.
    std::vector<mjtNum> &real(const char *p_name, const mjtNum *p_other, size_t p_count)
    {
        auto it = reals.find(p_name);
        return it != reals.end() ? it->second : (reals[p_name] = std::vector<mjtNum>(p_other, p_other + p_count));
    }
    std::vector<int> &integer(const char *p_name, const int *p_other, size_t p_count)
    {
        auto it = ints.find(p_name);
        return it != ints.end() ? it->second : (ints[p_name] = std::vector<int>(p_other, p_other + p_count));
    }
};

// The other model's field p_name, with any rows substituted.
template <typename T>
const T *with_substitutes(const Substitutes &p_substitutes, const char *p_name, const T *p_array)
{
    if constexpr (std::is_same_v<T, mjtNum>) {
        const auto it = p_substitutes.reals.find(p_name);
        return it != p_substitutes.reals.end() ? it->second.data() : p_array;
    } else if constexpr (std::is_same_v<T, int>) {
        const auto it = p_substitutes.ints.find(p_name);
        return it != p_substitutes.ints.end() ? it->second.data() : p_array;
    } else {
        return p_array;
    }
}

void copy_row(std::vector<mjtNum> &r_into, const mjtNum *p_from, int p_row, int p_columns)
{
    std::copy(p_from + p_row * p_columns, p_from + (p_row + 1) * p_columns, r_into.begin() + p_row * p_columns);
}

// The inertia tensor (3 x 3, row by row) of moments p_moments about the axes
// of p_quat.
void inertia_tensor(const mjtNum *p_quat, const mjtNum *p_moments, mjtNum *r_tensor)
{
    mjtNum axes[9];
    mju_quat2Mat(axes, p_quat);
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            r_tensor[3 * i + j] = 0;
            for (int k = 0; k < 3; k++) {
                r_tensor[3 * i + j] += axes[3 * i + k] * p_moments[k] * axes[3 * j + k];
            }
        }
    }
}

// Bodies' inertia. MuJoCo stores principal moments and the orientation of the
// principal axes. When two moments are equal (any symmetric body) the axes
// aren't unique, and the two models may pick different ones for the same
// inertia. So the tensors are compared; where they agree, the original's
// moments and axes stand in.
void substitute_body_inertia(Substitutes &r_substitutes, const mjModel *p_a, const mjModel *p_b)
{
    if (p_a->nbody != p_b->nbody) {
        return;
    }
    for (int i = 0; i < p_a->nbody; i++) {
        mjtNum tensor_a[9], tensor_b[9];
        inertia_tensor(&p_a->body_iquat[4 * i], &p_a->body_inertia[3 * i], tensor_a);
        inertia_tensor(&p_b->body_iquat[4 * i], &p_b->body_inertia[3 * i], tensor_b);
        // Relative to the largest moment, since moments are often tiny.
        const mjtNum scale = std::fmax(mju_max(p_a->body_inertia[3 * i], mju_max(p_a->body_inertia[3 * i + 1], p_a->body_inertia[3 * i + 2])), 1e-12);
        bool same = true;
        for (int k = 0; k < 9; k++) {
            same = same && std::fabs(tensor_a[k] - tensor_b[k]) <= TOLERANCE * scale;
        }
        if (same) {
            copy_row(r_substitutes.real("body_iquat", p_b->body_iquat, size_t(4) * p_b->nbody), p_a->body_iquat, i, 4);
            copy_row(r_substitutes.real("body_inertia", p_b->body_inertia, size_t(3) * p_b->nbody), p_a->body_inertia, i, 3);
        }
    }
}

// Primitive geoms' unused size numbers. MJCF lets a file give a sphere or a
// cylinder three size numbers, and MuJoCo keeps them all, though a sphere uses
// one and a cylinder two. They have no effect; the import has no place for
// them. The original's stand in for them.
void substitute_unused_sizes(Substitutes &r_substitutes, const mjModel *p_a, const mjModel *p_b)
{
    if (p_a->ngeom != p_b->ngeom) {
        return;
    }
    for (int g = 0; g < p_a->ngeom; g++) {
        const int type = p_a->geom_type[g];
        if (type != p_b->geom_type[g]) {
            continue;
        }
        int used = 3;
        if (type == mjGEOM_SPHERE) {
            used = 1;
        } else if (type == mjGEOM_CAPSULE || type == mjGEOM_CYLINDER) {
            used = 2;
        }
        for (int k = used; k < 3; k++) {
            if (p_a->geom_size[3 * g + k] != p_b->geom_size[3 * g + k]) {
                r_substitutes.real("geom_size", p_b->geom_size, size_t(3) * p_b->ngeom)[3 * g + k] = p_a->geom_size[3 * g + k];
            }
        }
    }
}

// Joint fields that have no effect: a free joint's axis and range, a ball
// joint's axis and lower range (it limits only how far it turns, range[1]),
// and the range of a joint that isn't limited. MuJoCo keeps whatever a class
// gave them (MJCF's <joint type="free"> takes a class's range, its <freejoint>
// doesn't), and the import leaves them at MuJoCo's built-in values.
void substitute_unused_joint_fields(Substitutes &r_substitutes, const mjModel *p_a, const mjModel *p_b)
{
    if (p_a->njnt != p_b->njnt) {
        return;
    }
    const size_t n = size_t(p_a->njnt);
    for (int j = 0; j < p_a->njnt; j++) {
        const int type = p_a->jnt_type[j];
        if (type != p_b->jnt_type[j]) {
            continue; // compared entry by entry, which reports the type
        }
        const bool unlimited = !p_a->jnt_limited[j] && !p_b->jnt_limited[j];
        if (type == mjJNT_FREE || type == mjJNT_BALL) {
            copy_row(r_substitutes.real("jnt_axis", p_b->jnt_axis, 3 * n), p_a->jnt_axis, j, 3);
        }
        if (type == mjJNT_FREE || type == mjJNT_BALL || unlimited) {
            std::vector<mjtNum> &range = r_substitutes.real("jnt_range", p_b->jnt_range, 2 * n);
            range[2 * j] = p_a->jnt_range[2 * j];
            if (type == mjJNT_FREE || unlimited) {
                range[2 * j + 1] = p_a->jnt_range[2 * j + 1];
            }
        }
    }
}

// Which of p_b's meshes has the name of each of p_a's, or -1. Meshes are
// matched by name: a model built from nodes adds them in the order geoms use
// them, not the order the file declares them.
std::vector<int> match_meshes(const mjModel *p_a, const mjModel *p_b)
{
    std::vector<int> match(size_t(p_a->nmesh), -1);
    for (int i = 0; i < p_a->nmesh; i++) {
        const char *name = mj_id2name(p_a, mjOBJ_MESH, i);
        if (name && name[0]) {
            match[i] = mj_name2id(p_b, mjOBJ_MESH, name);
        }
    }
    return match;
}

// Mesh geoms. MuJoCo moves a mesh geom to its mesh's center of mass and
// principal axes, which for a symmetric mesh aren't unique, so the geom's pose,
// size and bounding box (all in that frame) can differ between two models of
// the same mesh in the same place. What matters is where its vertices are: they
// are compared in the body's frame, in order. Where they agree, the original's
// pose, size and bounding box stand in, and its mesh number (geom_dataid) does
// for the matching mesh.
void compare_mesh_geoms(Array &r_differences, Substitutes &r_substitutes, const mjModel *p_a, const mjModel *p_b, const std::vector<int> &p_mesh_match)
{
    if (p_a->ngeom != p_b->ngeom) {
        return;
    }
    const size_t n = size_t(p_a->ngeom);
    int64_t differing = 0;
    double max_distance = 0.0;
    for (int g = 0; g < p_a->ngeom; g++) {
        // A primitive geom MJCF fitted to a mesh (type="box" mesh="...") keeps
        // that mesh as its geom_dataid, though only the fitting used it. The
        // same primitive without the link is the same geom.
        const bool primitive = p_a->geom_type[g] <= mjGEOM_BOX;
        if (primitive && p_b->geom_type[g] == p_a->geom_type[g] && p_a->geom_dataid[g] >= 0 && p_b->geom_dataid[g] < 0) {
            r_substitutes.integer("geom_dataid", p_b->geom_dataid, n)[g] = p_a->geom_dataid[g];
        }
        if (p_a->geom_type[g] != mjGEOM_MESH || p_b->geom_type[g] != mjGEOM_MESH) {
            continue; // compared entry by entry, which reports a different type
        }
        const int mesh_a = p_a->geom_dataid[g];
        const int mesh_b = p_b->geom_dataid[g];
        if (mesh_a < 0 || mesh_b < 0) {
            continue;
        }
        if (p_mesh_match[mesh_a] == mesh_b) {
            r_substitutes.integer("geom_dataid", p_b->geom_dataid, n)[g] = mesh_a;
        }

        double distance = INFINITY;
        const int count = p_a->mesh_vertnum[mesh_a];
        if (count == p_b->mesh_vertnum[mesh_b]) {
            distance = 0.0;
            const float *vertices_a = &p_a->mesh_vert[3 * p_a->mesh_vertadr[mesh_a]];
            const float *vertices_b = &p_b->mesh_vert[3 * p_b->mesh_vertadr[mesh_b]];
            for (int v = 0; v < count; v++) {
                mjtNum local_a[3], local_b[3], point_a[3], point_b[3];
                for (int k = 0; k < 3; k++) {
                    local_a[k] = vertices_a[3 * v + k];
                    local_b[k] = vertices_b[3 * v + k];
                }
                mju_rotVecQuat(point_a, local_a, &p_a->geom_quat[4 * g]);
                mju_rotVecQuat(point_b, local_b, &p_b->geom_quat[4 * g]);
                mju_addTo3(point_a, &p_a->geom_pos[3 * g]);
                mju_addTo3(point_b, &p_b->geom_pos[3 * g]);
                distance = std::fmax(distance, mju_dist3(point_a, point_b));
            }
        }
        // Vertices are single precision, so this is relative to the geom's size.
        if (distance <= TOLERANCE * std::fmax(1.0, p_a->geom_rbound[g])) {
            copy_row(r_substitutes.real("geom_pos", p_b->geom_pos, 3 * n), p_a->geom_pos, g, 3);
            copy_row(r_substitutes.real("geom_quat", p_b->geom_quat, 4 * n), p_a->geom_quat, g, 4);
            copy_row(r_substitutes.real("geom_size", p_b->geom_size, 3 * n), p_a->geom_size, g, 3);
            copy_row(r_substitutes.real("geom_aabb", p_b->geom_aabb, 6 * n), p_a->geom_aabb, g, 6);
        } else {
            differing++;
            max_distance = std::fmax(max_distance, distance);
        }
    }
    if (differing > 0) {
        String message = itos(differing) + String(differing == 1 ? " mesh geom has" : " mesh geoms have");
        message += std::isinf(max_distance) ? String(" a different number of vertices.") : String(" vertices up to ") + short_number(max_distance) + String(" apart.");
        add_difference(r_differences, "mesh geom vertices", message, differing, std::isinf(max_distance) ? 0.0 : max_distance);
    }
}

// The meshes themselves, matched by name: each must be there, with as many
// vertices and faces. Their vertices are compared where they are used, in
// compare_mesh_geoms. Left out: normals and texture coordinates (only used for
// drawing), the scale (an imported mesh's vertices are already scaled), the
// file path, and the convex hull. The hull is fixed by the vertices, which are
// compared to within rounding; what isn't fixed is whether qhull counts a point
// nearly coplanar with a hull face as a hull vertex, and MuJoCo re-centering a
// rebuilt mesh (by about 1e-9) is enough to tip that. Behavior is still
// checked by simulating.
void compare_meshes(Array &r_differences, const mjModel *p_a, const mjModel *p_b, const std::vector<int> &p_mesh_match)
{
    // Only the meshes the original's mesh geoms use matter to its simulation.
    std::vector<bool> used(size_t(p_a->nmesh), false);
    for (int g = 0; g < p_a->ngeom; g++) {
        if (p_a->geom_type[g] == mjGEOM_MESH && p_a->geom_dataid[g] >= 0) {
            used[p_a->geom_dataid[g]] = true;
        }
    }
    int64_t missing = 0;
    String first_missing;
    int64_t differing = 0;
    String first_differing;
    for (int i = 0; i < p_a->nmesh; i++) {
        if (!used[i]) {
            continue;
        }
        const char *name = mj_id2name(p_a, mjOBJ_MESH, i);
        const String label = String("'") + String::utf8(name ? name : "") + String("'");
        const int j = p_mesh_match[i];
        if (j < 0) {
            if (missing++ == 0) {
                first_missing = label;
            }
            continue;
        }
        if (p_a->mesh_vertnum[i] != p_b->mesh_vertnum[j] || p_a->mesh_facenum[i] != p_b->mesh_facenum[j]) {
            if (differing++ == 0) {
                // The counts, original against import.
                first_differing = label + String(" (vertices ") + itos(p_a->mesh_vertnum[i]) + String(" and ") + itos(p_b->mesh_vertnum[j])
                        + String(", faces ") + itos(p_a->mesh_facenum[i]) + String(" and ") + itos(p_b->mesh_facenum[j]) + String(")");
            }
        }
    }
    if (missing > 0) {
        add_difference(r_differences, "meshes", itos(missing) + String(missing == 1 ? " mesh is" : " meshes are")
                + String(" missing from the import, the first: ") + first_missing + String("."), missing, 0.0);
    }
    if (differing > 0) {
        add_difference(r_differences, "mesh shapes", itos(differing) + String(differing == 1 ? " mesh has" : " meshes have")
                + String(" different numbers of vertices or faces, the first: ") + first_differing + String("."), differing, 0.0);
    }
}

} // namespace

// The comparison is driven by lists that MuJoCo publishes as "X macros": a
// macro such as MJMODEL_POINTERS expands to one X(type, name, rows, columns)
// per array in mjModel. Defining X before using the list turns it into one
// piece of code per field.
//
// Some of the row and column counts are themselves model fields (written
// MJ_M(n)). MJMODEL_POINTERS_PREAMBLE(m) declares them as local variables for
// one model, m, which is why each field's size is worked out inside a small
// function taking the model. Most of those variables go unused in any one
// function, hence the warning being turned off here.
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-variable"
#endif

Array mujoco_compare_models(const mjModel *p_original, const mjModel *p_other, int p_steps)
{
    Array differences;
    const mjModel *a = p_original;
    const mjModel *b = p_other;

    // 1. Sizes: how many bodies, joints, geoms and so on.
#define X(name) \
    if (!is_skipped_size(#name) && a->name != b->name) { \
        add_difference(differences, #name, String("The original has ") + itos(int64_t(a->name)) + String(", the import has ") + itos(int64_t(b->name)) + String("."), 1, 0.0); \
    }
    MJMODEL_SIZES
#undef X

    // 2. Options.
    if (std::memcmp(&a->opt, &b->opt, sizeof(mjOption)) != 0) {
        add_difference(differences, "opt", "The physics options differ.", 1, 0.0);
    }

    // 3. Entries that are compared as a whole, or partly: bodies' inertia,
    // primitives' unused sizes, meshes and mesh geoms. Where they agree, the original's numbers stand in below.
    Substitutes substitutes;
    substitute_body_inertia(substitutes, a, b);
    substitute_unused_sizes(substitutes, a, b);
    substitute_unused_joint_fields(substitutes, a, b);
    const std::vector<int> mesh_match = match_meshes(a, b);
    compare_meshes(differences, a, b, mesh_match);
    compare_mesh_geoms(differences, substitutes, a, b, mesh_match);

    // 4. Every array field, entry by entry.
#define X(type, name, rows, columns) \
    { \
        auto row_count = [](const mjModel *m) -> size_t { MJMODEL_POINTERS_PREAMBLE(m); return size_t(m->rows); }; \
        auto column_count = [](const mjModel *m) -> size_t { MJMODEL_POINTERS_PREAMBLE(m); return size_t(columns); }; \
        compare_field<type>(differences, #name, a->name, with_substitutes<type>(substitutes, #name, b->name), \
                row_count(a) * column_count(a), row_count(b) * column_count(b), int(column_count(a))); \
    }
    MJMODEL_POINTERS
#undef X

    // 5. Names, where the original has them.
    compare_names(differences, a, b, mjOBJ_BODY, a->nbody, b->nbody, "body names");
    compare_names(differences, a, b, mjOBJ_JOINT, a->njnt, b->njnt, "joint names");
    compare_names(differences, a, b, mjOBJ_GEOM, a->ngeom, b->ngeom, "geom names");

    // 6. Behavior: simulate both from their initial state and compare where
    // the joints end up. Only meaningful if they have the same joints.
    if (p_steps > 0 && a->nq == b->nq && a->nv == b->nv && a->nu == b->nu) {
        mjData *data_a = mj_makeData(a);
        mjData *data_b = mj_makeData(b);
        for (int i = 0; i < p_steps; i++) {
            mj_step(a, data_a);
            mj_step(b, data_b);
        }
        int64_t differing = 0;
        double max_difference = 0.0;
        for (int i = 0; i < a->nq; i++) {
            if (!close_enough(data_a->qpos[i], data_b->qpos[i], TRAJECTORY_TOLERANCE)) {
                differing++;
                max_difference = std::fmax(max_difference, std::fabs(data_a->qpos[i] - data_b->qpos[i]));
            }
        }
        if (differing > 0) {
            add_difference(differences, "simulation", String("After ") + itos(p_steps) + String(" steps, ") + itos(differing) + String(" of ")
                    + itos(int64_t(a->nq)) + String(" joint positions differ, by up to ") + short_number(max_difference) + String("."), differing, max_difference);
        }
        mj_deleteData(data_a);
        mj_deleteData(data_b);
    }

    return differences;
}

#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
