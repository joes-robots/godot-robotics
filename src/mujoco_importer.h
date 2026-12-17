#pragma once

#include <vector>

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/string.hpp>
#include <mujoco/mujoco.h>

class MujocoWorld;
class MujocoElement;

// Reads an MJCF file (MuJoCo's XML format) into the same nodes you would build
// by hand: a MujocoWorld with MujocoBody, MujocoGeom, MujocoJoint,
// MujocoInertial and MujocoDefault nodes below it.
//
//   var importer := MujocoImporter.new()
//   var world := importer.import_file("res://robot.xml")
//   if world == null:
//       print(importer.get_error())
//   print(importer.get_report_text())
//
// How it works. MuJoCo parses the file into a spec, and compiles the spec into
// a model. The importer walks the spec for the structure (which bodies, geoms
// and joints there are, how they nest, what they are called) and takes the
// numbers from the compiled model, where MuJoCo has already resolved every
// alternative way MJCF has of writing them: angles in degrees, orientations as
// euler angles, capsules given by their two ends, poses nested in frames.
//
// Default classes are kept: each becomes a MujocoDefault holding what the file
// changes in it, bodies keep their childclass and elements their class, and an
// element stores only the values its class doesn't give it.
//
// What it leaves out. Anything there is no node or attribute for is skipped,
// never approximated, and listed in the report.
//
// Meshes. Each mesh the file's geoms use becomes an ArrayMesh, shared by the
// geoms that use it. Its vertices are as MuJoCo compiled them: centered on the
// mesh's center of mass and turned to its principal axes (not in the mesh
// file's own frame), which keeps the rebuilt model's contacts the same. They
// are held in memory (embedded in the world) until save_meshes() writes them
// to files, which the editor's Import MJCF command does before saving the
// scene.
class MujocoImporter : public godot::RefCounted {
    GDCLASS(MujocoImporter, godot::RefCounted);

public:
    // Both return a new MujocoWorld that is not in the scene tree, or null on
    // failure (see get_error). The caller owns the returned node.
    MujocoWorld *import_file(const godot::String &p_path);
    MujocoWorld *import_string(const godot::String &p_xml);

    // Why the last import failed; empty if it succeeded.
    godot::String get_error() const;

    // What the last import left out or changed. Each entry is a Dictionary:
    //   kind     "skipped_element", "skipped_attribute" or "note"
    //   element  the name of the element concerned, or "" for the whole file
    //   message  what happened, in words
    godot::Array get_report() const;
    // The same, as text: one line per entry.
    godot::String get_report_text() const;

    // Checks an imported world against the MJCF it came from: compiles the
    // original, and compares it with p_world's compiled model field by field
    // and by simulating both (see mujoco_verify.h for exactly what is
    // compared). p_world must be in the scene tree and compiled.
    //
    // Returns one Dictionary per difference, with "field", "message", "count"
    // and "max_difference"; an empty array means the models match. If the
    // check itself can't be made, the single entry has the field "error".
    // Does not affect get_error() or get_report().
    godot::Array verify_file(MujocoWorld *p_world, const godot::String &p_path);
    godot::Array verify_string(MujocoWorld *p_world, const godot::String &p_xml);
    // Differences as text, one line each; "No differences." for an empty array.
    static godot::String differences_to_text(const godot::Array &p_differences);

    // Saves the meshes of the last import as binary resources (.res), one per
    // mesh, named after it, in p_directory (created if need be). The imported
    // geoms then refer to the files instead of embedding the meshes, so a
    // scene saved afterwards stays small. Existing files are not overwritten:
    // a name already taken is numbered.
    godot::Error save_meshes(const godot::String &p_directory);
    // True if the last import made any meshes.
    bool has_meshes() const;

protected:
    static void _bind_methods();

private:
    godot::Array verify(MujocoWorld *p_world, mjSpec *p_spec, const godot::String &p_parse_error);

    godot::String error;
    godot::Array report;
    // The ArrayMesh made for each mesh of the compiled model, by mesh id;
    // invalid for a mesh no imported geom uses.
    std::vector<godot::Ref<godot::ArrayMesh>> meshes;

    MujocoWorld *build(mjSpec *p_spec, const godot::String &p_fallback_name);
    void import_options(MujocoWorld *p_world, const mjModel *p_model);
    void import_classes(MujocoWorld *p_world, mjSpec *p_spec);
    // Gives p_node a default_class if the class MuJoCo gave p_element isn't
    // the one p_node would use anyway.
    static void assign_class(MujocoElement *p_node, mjsElement *p_element);
    void import_children(godot::Node *p_parent, MujocoWorld *p_world, mjsBody *p_body, const mjModel *p_model);
    void import_body(godot::Node *p_parent, MujocoWorld *p_world, mjsBody *p_body, const mjModel *p_model);
    void import_geom(godot::Node *p_parent, MujocoWorld *p_world, mjsGeom *p_geom, const mjModel *p_model);
    void import_joint(godot::Node *p_parent, MujocoWorld *p_world, mjsJoint *p_joint, const mjModel *p_model);
    void import_inertial(godot::Node *p_parent, MujocoWorld *p_world, int p_body_id, const mjModel *p_model);
    // The ArrayMesh for mesh p_mesh_id of p_model, made on first use.
    godot::Ref<godot::ArrayMesh> get_mesh(int p_mesh_id, const mjModel *p_model);
    void report_other_elements(mjSpec *p_spec);

    // Adds p_node under p_parent, named after p_element (or p_default_name if
    // it has no name), and makes it keep its exact MJCF name.
    void add_node(godot::Node *p_parent, MujocoWorld *p_world, MujocoElement *p_node, mjsElement *p_element, const godot::String &p_default_name);
    // Sets an attribute if p_value differs from what the node has anyway.
    static void set_if_different(MujocoElement *p_node, const godot::String &p_attribute, const godot::Variant &p_value);
    void add_report(const godot::String &p_kind, const godot::String &p_element, const godot::String &p_message);
};
