#include "mujoco_importer.h"

#include <cmath>
#include <map>

#include <godot_cpp/classes/dir_access.hpp>
#include <godot_cpp/classes/file_access.hpp>
#include <godot_cpp/classes/project_settings.hpp>
#include <godot_cpp/classes/resource_saver.hpp>
#include <godot_cpp/classes/xml_parser.hpp>
#include <godot_cpp/variant/dictionary.hpp>

#include "mujoco_body.h"
#include "mujoco_convert.h"
#include "mujoco_default.h"
#include "mujoco_geom.h"
#include "mujoco_inertial.h"
#include "mujoco_joint.h"
#include "mujoco_options.h"
#include "mujoco_verify.h"
#include "mujoco_world.h"

using namespace godot;

namespace {

// The name an element has in the MJCF file; empty if it has none.
String element_name(mjsElement *p_element)
{
    return String::utf8(mjs_getString(mjs_getName(p_element)));
}

// A name for reports: the element's own, or a description if it has none.
String describe(mjsElement *p_element, const char *p_kind)
{
    const String name = element_name(p_element);
    return name.is_empty() ? String("(unnamed ") + p_kind + String(")") : name;
}

// A node's path from the world, as MujocoElement would compute it once in the tree.
String path_from(const Node *p_world, const Node *p_node)
{
    String path = p_node->get_name();
    for (const Node *node = p_node->get_parent(); node && node != p_world; node = node->get_parent()) {
        path = String(node->get_name()) + String("/") + path;
    }
    return path;
}

bool differs(const mjtNum *p_a, const mjtNum *p_b, int p_count)
{
    for (int i = 0; i < p_count; i++) {
        if (p_a[i] != p_b[i]) {
            return true;
        }
    }
    return false;
}

} // namespace

void MujocoImporter::_bind_methods()
{
    ClassDB::bind_method(D_METHOD("import_file", "path"), &MujocoImporter::import_file);
    ClassDB::bind_method(D_METHOD("import_string", "xml"), &MujocoImporter::import_string);
    ClassDB::bind_method(D_METHOD("get_error"), &MujocoImporter::get_error);
    ClassDB::bind_method(D_METHOD("get_report"), &MujocoImporter::get_report);
    ClassDB::bind_method(D_METHOD("get_report_text"), &MujocoImporter::get_report_text);
    ClassDB::bind_method(D_METHOD("verify_file", "world", "path"), &MujocoImporter::verify_file);
    ClassDB::bind_method(D_METHOD("verify_string", "world", "xml"), &MujocoImporter::verify_string);
    ClassDB::bind_static_method("MujocoImporter", D_METHOD("differences_to_text", "differences"), &MujocoImporter::differences_to_text);
    ClassDB::bind_method(D_METHOD("save_meshes", "directory"), &MujocoImporter::save_meshes);
    ClassDB::bind_method(D_METHOD("has_meshes"), &MujocoImporter::has_meshes);
}

String MujocoImporter::get_error() const
{
    return error;
}

Array MujocoImporter::get_report() const
{
    return report.duplicate(true);
}

String MujocoImporter::get_report_text() const
{
    String text;
    for (int i = 0; i < report.size(); i++) {
        const Dictionary entry = report[i];
        const String element = entry["element"];
        if (!element.is_empty()) {
            text += element + String(": ");
        }
        text += String(entry["message"]) + String("\n");
    }
    return text;
}

void MujocoImporter::add_report(const String &p_kind, const String &p_element, const String &p_message)
{
    Dictionary entry;
    entry["kind"] = p_kind;
    entry["element"] = p_element;
    entry["message"] = p_message;
    report.push_back(entry);
}

MujocoWorld *MujocoImporter::import_file(const String &p_path)
{
    error = String();
    report.clear();

    // MuJoCo opens the file itself (so that files it includes are found beside
    // it), and needs a real path, not a res:// one.
    const String path = ProjectSettings::get_singleton()->globalize_path(p_path);
    char parse_error[1024] = "";
    mjSpec *spec = mj_parseXML(path.utf8().get_data(), nullptr, parse_error, sizeof(parse_error));
    if (!spec) {
        error = String("Could not read '") + p_path + String("': ") + String::utf8(parse_error);
        return nullptr;
    }
    return build(spec, p_path.get_file().get_basename());
}

MujocoWorld *MujocoImporter::import_string(const String &p_xml)
{
    error = String();
    report.clear();

    char parse_error[1024] = "";
    mjSpec *spec = mj_parseXMLString(p_xml.utf8().get_data(), nullptr, parse_error, sizeof(parse_error));
    if (!spec) {
        error = String("Could not read the MJCF text: ") + String::utf8(parse_error);
        return nullptr;
    }
    return build(spec, "MujocoWorld");
}

// Takes ownership of p_spec.
MujocoWorld *MujocoImporter::build(mjSpec *p_spec, const String &p_fallback_name)
{
    mjModel *model = mj_compile(p_spec, nullptr);
    if (!model) {
        error = String("The MJCF model does not compile: ") + String::utf8(mjs_getError(p_spec));
        mj_deleteSpec(p_spec);
        return nullptr;
    }

    MujocoWorld *world = memnew(MujocoWorld);
    const String model_name = String::utf8(mjs_getString(p_spec->modelname));
    // "MuJoCo Model" is what MuJoCo calls a model that doesn't name itself.
    const bool is_named = !model_name.is_empty() && model_name != String("MuJoCo Model");
    world->set_name((is_named ? model_name : p_fallback_name).validate_node_name());

    meshes.assign(size_t(model->nmesh), Ref<ArrayMesh>());
    import_options(world, model);
    // Classes first: elements are given theirs as they are imported, and only
    // store what their class doesn't give them.
    import_classes(world, p_spec);
    import_children(world, world, mjs_findBody(p_spec, "world"), model);
    report_other_elements(p_spec);

    // Meshes are imported as the geoms that use them are. One that no imported
    // geom uses (an unused asset, or a mesh only a skipped geom used) is gone.
    int unused_meshes = 0;
    for (const Ref<ArrayMesh> &mesh : meshes) {
        unused_meshes += mesh.is_null() ? 1 : 0;
    }
    if (unused_meshes > 0) {
        add_report("skipped_element", "", itos(unused_meshes) + String(unused_meshes == 1 ? " mesh was" : " meshes were")
                + String(" left out: no imported geom uses ") + String(unused_meshes == 1 ? "it." : "them."));
    }

    mj_deleteModel(model);
    mj_deleteSpec(p_spec);
    return world;
}

// ---- Options ----

void MujocoImporter::import_options(MujocoWorld *p_world, const mjModel *p_model)
{
    // Every option the world exposes, set where the file changes it.
    List<PropertyInfo> properties;
    mujoco_options::get_property_list(&properties);
    for (const PropertyInfo &property : properties) {
        Variant value, default_value;
        if (!mujoco_options::get(p_model->opt, property.name, value)) {
            continue; // the inspector group heading
        }
        mujoco_options::get_default(property.name, default_value);
        if (value != default_value) {
            p_world->set(property.name, value);
        }
    }

    // Options the world has no property for.
    mjOption defaults;
    mj_defaultOption(&defaults);
    const mjOption &option = p_model->opt;
    if (option.disableflags != defaults.disableflags || option.enableflags != defaults.enableflags) {
        add_report("skipped_attribute", "", "The option flags (<flag>) are not supported; MuJoCo's defaults are used.");
    }
    if (differs(option.o_solref, defaults.o_solref, mjNREF) || differs(option.o_solimp, defaults.o_solimp, mjNIMP)
            || differs(option.o_friction, defaults.o_friction, 5)) {
        add_report("skipped_attribute", "", "The contact override options (o_solref, o_solimp, o_friction) are not supported.");
    }
}

// ---- Default classes ----

// Each class in the file becomes a MujocoDefault, nested as in the file (main,
// the root class, holds the others), holding only what it changes from its
// parent class. MuJoCo offers no list of a spec's classes or of which is in
// which, but its MJCF writer writes the whole tree, so that is read for names
// and nesting, and the values come from the spec's classes.
void MujocoImporter::import_classes(MujocoWorld *p_world, mjSpec *p_spec)
{
    char error[1024] = "";
    char probe[1];
    const int size = mj_saveXMLString(p_spec, probe, sizeof(probe), error, sizeof(error));
    std::string xml(size > 0 ? size + 1 : 1, '\0');
    if (size < 0 || mj_saveXMLString(p_spec, xml.data(), size + 1, error, sizeof(error)) != 0) {
        add_report("note", "", String("The default classes could not be read (") + String::utf8(error) + String("); each element carries the values it inherits instead."));
        return;
    }

    Ref<XMLParser> parser;
    parser.instantiate();
    parser->open_buffer(String::utf8(xml.c_str()).to_utf8_buffer());
    std::vector<MujocoDefault *> open; // the classes the parser is inside
    const bool degrees = p_spec->compiler.degree;
    while (parser->read() == OK) {
        const XMLParser::NodeType type = parser->get_node_type();
        if ((type != XMLParser::NODE_ELEMENT && type != XMLParser::NODE_ELEMENT_END) || parser->get_node_name() != String("default")) {
            continue;
        }
        if (type == XMLParser::NODE_ELEMENT_END) {
            if (!open.empty()) {
                open.pop_back();
            }
            continue;
        }

        // The outermost <default> has no class attribute: it is main.
        String name = parser->get_named_attribute_value_safe("class");
        name = name.is_empty() ? String("main") : name;
        MujocoDefault *parent = open.empty() ? nullptr : open.back();
        MujocoDefault *node = memnew(MujocoDefault);
        node->set_name(name.validate_node_name());
        (parent ? static_cast<Node *>(parent) : static_cast<Node *>(p_world))->add_child(node, true);
        node->set_owner(p_world);
        if (String(node->get_name()) != name) {
            node->set_class_name_override(name); // not a valid node name, or taken
        }

        const auto spec_class = [p_spec](const MujocoDefault *p_class) -> const mjsDefault * {
            return p_class->is_main() ? mjs_getSpecDefault(p_spec) : mjs_findDefault(p_spec, p_class->get_class_name().utf8().get_data());
        };
        if (const mjsDefault *values = spec_class(node)) {
            node->import_from_spec(values, parent ? spec_class(parent) : nullptr, degrees);
        }
        if (!parser->is_empty()) {
            open.push_back(node);
        }
    }
}

void MujocoImporter::assign_class(MujocoElement *p_node, mjsElement *p_element)
{
    const mjsDefault *given = mjs_getDefault(p_element);
    if (!given) {
        return;
    }
    const String name = String::utf8(mjs_getString(mjs_getName(given->element)));
    const MujocoDefault *used = p_node->get_used_class();
    // Without a main class node, "main" is MuJoCo's built-ins, which an
    // element without a class uses anyway.
    const String would_use = used ? used->get_class_name() : String("main");
    if (name != would_use) {
        p_node->set_default_class(name);
    }
}

// ---- The body tree ----

void MujocoImporter::add_node(Node *p_parent, MujocoWorld *p_world, MujocoElement *p_node, mjsElement *p_element, const String &p_default_name)
{
    const String name = element_name(p_element);
    // Node names can't contain a few characters that MJCF names can.
    p_node->set_name(name.is_empty() ? p_default_name : name.validate_node_name());
    // `true` makes Godot rename the node if a sibling already has its name.
    p_parent->add_child(p_node, true);
    // Owned by the world, so that saving the world as a scene includes it.
    p_node->set_owner(p_world);

    // The compiled name would be the node's path. Where that isn't the name
    // the file gave it, keep the file's.
    if (!name.is_empty() && path_from(p_world, p_node) != name) {
        p_node->set_mujoco_name_override(name);
    }
}

void MujocoImporter::set_if_different(MujocoElement *p_node, const String &p_attribute, const Variant &p_value)
{
    // Before anything is set, reading an attribute gives the value it would
    // have anyway. Only a different value needs storing.
    if (p_node->get(p_attribute) != p_value) {
        p_node->set(p_attribute, p_value);
    }
}

// Imports what is directly inside p_body: its joints, its geoms, then its
// child bodies. p_parent is the node standing for p_body.
void MujocoImporter::import_children(Node *p_parent, MujocoWorld *p_world, mjsBody *p_body, const mjModel *p_model)
{
    // The 0 means "direct children only".
    for (mjsElement *e = mjs_firstChild(p_body, mjOBJ_JOINT, 0); e; e = mjs_nextChild(p_body, e, 0)) {
        import_joint(p_parent, p_world, mjs_asJoint(e), p_model);
    }
    for (mjsElement *e = mjs_firstChild(p_body, mjOBJ_GEOM, 0); e; e = mjs_nextChild(p_body, e, 0)) {
        import_geom(p_parent, p_world, mjs_asGeom(e), p_model);
    }
    for (mjsElement *e = mjs_firstChild(p_body, mjOBJ_BODY, 0); e; e = mjs_nextChild(p_body, e, 0)) {
        import_body(p_parent, p_world, mjs_asBody(e), p_model);
    }
}

void MujocoImporter::import_body(Node *p_parent, MujocoWorld *p_world, mjsBody *p_body, const mjModel *p_model)
{
    // Every element of the spec knows which entry of the compiled model it became.
    const int id = mjs_getId(p_body->element);
    const String name = describe(p_body->element, "body");
    if (id < 0) {
        add_report("skipped_element", name, "This body is not in the compiled model (MuJoCo merged or removed it), so it was skipped with everything in it.");
        return;
    }

    MujocoBody *body = memnew(MujocoBody);
    add_node(p_parent, p_world, body, p_body->element, "Body");
    body->set_child_class(String::utf8(mjs_getString(p_body->childclass)));
    // The body's pose relative to its parent body.
    body->set_transform(mujoco_convert::to_godot(&p_model->body_pos[3 * id], &p_model->body_quat[4 * id]));
    set_if_different(body, "mocap", p_model->body_mocapid[id] >= 0);

    // The body's mass and inertia come from an <inertial> element if it has
    // one, unless the compiler is told to always use the geoms (or never to).
    const int inertia_from_geoms = mjs_getSpec(p_body->element)->compiler.inertiafromgeom;
    if (inertia_from_geoms == mjINERTIAFROMGEOM_FALSE || (inertia_from_geoms == mjINERTIAFROMGEOM_AUTO && p_body->explicitinertial)) {
        import_inertial(body, p_world, id, p_model);
    }
    if (p_body->gravcomp != 0) {
        add_report("skipped_attribute", name, "Gravity compensation (gravcomp) is not supported.");
    }

    import_children(body, p_world, p_body, p_model);
}

void MujocoImporter::import_inertial(Node *p_parent, MujocoWorld *p_world, int p_body_id, const mjModel *p_model)
{
    // <inertial> has no name of its own in MJCF.
    MujocoInertial *inertial = memnew(MujocoInertial);
    inertial->set_name("Inertial");
    p_parent->add_child(inertial, true);
    inertial->set_owner(p_world);
    // MuJoCo has already turned fullinertia into principal moments and axes.
    inertial->set_transform(mujoco_convert::to_godot(&p_model->body_ipos[3 * p_body_id], &p_model->body_iquat[4 * p_body_id]));
    set_if_different(inertial, "mass", p_model->body_mass[p_body_id]);
    // MuJoCo's moments about x, y, z are Godot's about x, z, y.
    const mjtNum *moments = &p_model->body_inertia[3 * p_body_id];
    set_if_different(inertial, "inertia", Vector3(moments[0], moments[2], moments[1]));
}

void MujocoImporter::import_geom(Node *p_parent, MujocoWorld *p_world, mjsGeom *p_geom, const mjModel *p_model)
{
    const int id = mjs_getId(p_geom->element);
    const String name = describe(p_geom->element, "geom");
    if (id < 0) {
        add_report("skipped_element", name, "This geom is not in the compiled model, so it was skipped.");
        return;
    }

    const int shape = p_model->geom_type[id];
    const bool supported = shape == mjGEOM_PLANE || shape == mjGEOM_SPHERE || shape == mjGEOM_CAPSULE
            || shape == mjGEOM_ELLIPSOID || shape == mjGEOM_CYLINDER || shape == mjGEOM_BOX || shape == mjGEOM_MESH;
    if (!supported) {
        const char *shape_name = shape == mjGEOM_HFIELD ? "height field" : shape == mjGEOM_SDF ? "signed distance field" : "this kind of";
        add_report("skipped_element", name, String("Geoms of ") + shape_name + String(" shape are not supported; the geom was skipped. Its body is missing its mass and collision."));
        return;
    }

    MujocoGeom *geom = memnew(MujocoGeom);
    add_node(p_parent, p_world, geom, p_geom->element, "Geom");
    assign_class(geom, p_geom->element);
    // For a mesh geom this is the mesh's center of mass and principal axes,
    // where MuJoCo moves a compiled mesh geom to; see get_mesh.
    geom->set_transform(mujoco_convert::to_godot(&p_model->geom_pos[3 * id], &p_model->geom_quat[4 * id]));
    set_if_different(geom, "shape", shape);

    if (shape == mjGEOM_MESH) {
        const int mesh_id = p_model->geom_dataid[id];
        geom->set("mesh", get_mesh(mesh_id, p_model));

        // The asset's settings, from the spec (the compiled model doesn't keep them).
        mjsMesh *asset = mjs_asMesh(mjs_findElement(mjs_getSpec(p_geom->element), mjOBJ_MESH, mj_id2name(p_model, mjOBJ_MESH, mesh_id)));
        if (asset) {
            set_if_different(geom, "mesh_inertia", int(asset->inertia));
            set_if_different(geom, "max_hull_vertices", asset->maxhullvert);
        }
    }

    // The compiled size, laid out as MujocoGeom's size attributes (see there).
    const mjtNum *size = &p_model->geom_size[3 * id];
    switch (shape) {
        case mjGEOM_SPHERE:
            set_if_different(geom, "radius", size[0]);
            break;
        case mjGEOM_CAPSULE:
        case mjGEOM_CYLINDER:
            set_if_different(geom, "radius", size[0]);
            set_if_different(geom, "half_length", size[1]);
            break;
        case mjGEOM_BOX:
            set_if_different(geom, "half_extents", Vector3(size[0], size[2], size[1]));
            break;
        case mjGEOM_ELLIPSOID:
            set_if_different(geom, "radii", Vector3(size[0], size[2], size[1]));
            break;
        case mjGEOM_PLANE:
            set_if_different(geom, "plane_half_size", Vector2(size[0], size[1]));
            set_if_different(geom, "grid_spacing", size[2]);
            break;
    }

    const float *rgba = &p_model->geom_rgba[4 * id];
    set_if_different(geom, "color", Color(rgba[0], rgba[1], rgba[2], rgba[3]));
    set_if_different(geom, "friction_sliding", p_model->geom_friction[3 * id]);
    set_if_different(geom, "friction_torsional", p_model->geom_friction[3 * id + 1]);
    set_if_different(geom, "friction_rolling", p_model->geom_friction[3 * id + 2]);
    set_if_different(geom, "contype", p_model->geom_contype[id]);
    set_if_different(geom, "conaffinity", p_model->geom_conaffinity[id]);
    // Mass and density are inputs to the compiler and are not kept per geom in
    // the compiled model, so these two come from the spec.
    set_if_different(geom, "density", p_geom->density);
    if (!std::isnan(p_geom->mass)) {
        set_if_different(geom, "mass", p_geom->mass);
    }

    // Attributes MujocoGeom doesn't have.
    mjsGeom defaults;
    mjs_defaultGeom(&defaults);
    PackedStringArray unsupported;
    if (p_geom->condim != defaults.condim) unsupported.push_back("condim");
    if (p_geom->priority != defaults.priority) unsupported.push_back("priority");
    if (p_geom->solmix != defaults.solmix) unsupported.push_back("solmix");
    if (differs(p_geom->solref, defaults.solref, mjNREF)) unsupported.push_back("solref");
    if (differs(p_geom->solimp, defaults.solimp, mjNIMP)) unsupported.push_back("solimp");
    if (p_geom->margin != defaults.margin) unsupported.push_back("margin");
    if (p_geom->gap != defaults.gap) unsupported.push_back("gap");
    if (p_geom->group != defaults.group) unsupported.push_back("group");
    if (p_geom->fluid_ellipsoid != defaults.fluid_ellipsoid) unsupported.push_back("fluidshape");
    if (p_geom->typeinertia != defaults.typeinertia) unsupported.push_back("shellinertia");
    if (!String::utf8(mjs_getString(p_geom->material)).is_empty()) unsupported.push_back("material");
    if (!unsupported.is_empty()) {
        add_report("skipped_attribute", name, String("Not supported, so MuJoCo's defaults are used: ") + String(", ").join(unsupported) + String("."));
    }
}

void MujocoImporter::import_joint(Node *p_parent, MujocoWorld *p_world, mjsJoint *p_joint, const mjModel *p_model)
{
    const int id = mjs_getId(p_joint->element);
    const String name = describe(p_joint->element, "joint");
    if (id < 0) {
        add_report("skipped_element", name, "This joint is not in the compiled model, so it was skipped.");
        return;
    }

    MujocoJoint *joint = memnew(MujocoJoint);
    add_node(p_parent, p_world, joint, p_joint->element, "Joint");
    assign_class(joint, p_joint->element);
    const int type = p_model->jnt_type[id];
    set_if_different(joint, "type", type);
    // The anchor. The node is left unrotated, so the axis attribute is the
    // joint's axis in its body, as in the file.
    joint->set_position(mujoco_convert::to_godot(&p_model->jnt_pos[3 * id]));
    if (type == mjJNT_HINGE || type == mjJNT_SLIDE) {
        set_if_different(joint, "axis", mujoco_convert::to_godot(&p_model->jnt_axis[3 * id]));
    }

    // Limits, already in radians and with "auto" resolved to yes or no.
    if (type != mjJNT_FREE) {
        set_if_different(joint, "limited", bool(p_model->jnt_limited[id]));
    }
    if (type != mjJNT_FREE && p_model->jnt_limited[id]) {
        if (type != mjJNT_BALL) {
            set_if_different(joint, "range_lower", p_model->jnt_range[2 * id]);
        }
        set_if_different(joint, "range_upper", p_model->jnt_range[2 * id + 1]);
    }

    // Per-joint values live in jnt_ arrays; per-degree-of-freedom ones in dof_
    // arrays, starting at the joint's first degree of freedom.
    const int qpos_address = p_model->jnt_qposadr[id];
    const int dof = p_model->jnt_dofadr[id];
    if (type == mjJNT_HINGE || type == mjJNT_SLIDE) {
        // The reference value is the joint's position in the model's initial pose.
        set_if_different(joint, "ref", p_model->qpos0[qpos_address]);
        set_if_different(joint, "springref", p_model->qpos_spring[qpos_address]);
    }
    set_if_different(joint, "stiffness", p_model->jnt_stiffness[id]);
    set_if_different(joint, "damping", p_model->dof_damping[dof]);
    set_if_different(joint, "armature", p_model->dof_armature[dof]);
    set_if_different(joint, "frictionloss", p_model->dof_frictionloss[dof]);

    // Attributes MujocoJoint doesn't have.
    mjsJoint defaults;
    mjs_defaultJoint(&defaults);
    PackedStringArray unsupported;
    if (differs(&p_joint->stiffness[1], &defaults.stiffness[1], mjNPOLY)) unsupported.push_back("higher-order stiffness");
    if (differs(&p_joint->damping[1], &defaults.damping[1], mjNPOLY)) unsupported.push_back("higher-order damping");
    if (p_joint->margin != defaults.margin) unsupported.push_back("margin");
    if (differs(p_joint->solref_limit, defaults.solref_limit, mjNREF)) unsupported.push_back("solreflimit");
    if (differs(p_joint->solimp_limit, defaults.solimp_limit, mjNIMP)) unsupported.push_back("solimplimit");
    if (differs(p_joint->solref_friction, defaults.solref_friction, mjNREF)) unsupported.push_back("solreffriction");
    if (differs(p_joint->solimp_friction, defaults.solimp_friction, mjNIMP)) unsupported.push_back("solimpfriction");
    if (p_joint->actfrcrange[0] != 0 || p_joint->actfrcrange[1] != 0) unsupported.push_back("actuatorfrcrange");
    if (p_joint->group != defaults.group) unsupported.push_back("group");
    if (!unsupported.is_empty()) {
        add_report("skipped_attribute", name, String("Not supported, so MuJoCo's defaults are used: ") + String(", ").join(unsupported) + String("."));
    }
}

// ---- Meshes ----

Ref<ArrayMesh> MujocoImporter::get_mesh(int p_mesh_id, const mjModel *p_model)
{
    if (meshes[p_mesh_id].is_valid()) {
        return meshes[p_mesh_id];
    }

    // The vertices stay as MuJoCo compiled them: scaled, and moved to the
    // mesh's center of mass and principal axes, not back to the frame of the
    // file they came from. Rotating them back in single precision moves them
    // by rounding, and a convex hull with coplanar faces can come out
    // differently from that, changing contacts. Kept as they are, rebuilding
    // gives MuJoCo almost exactly its own numbers, and the simulation matches.
    // So an imported mesh's origin is its center of mass, not its file's origin.
    const float *vertices = &p_model->mesh_vert[3 * p_model->mesh_vertadr[p_mesh_id]];
    const float *normals = &p_model->mesh_normal[3 * p_model->mesh_normaladr[p_mesh_id]];
    const int *faces = &p_model->mesh_face[3 * p_model->mesh_faceadr[p_mesh_id]];
    const int *face_normals = &p_model->mesh_facenormal[3 * p_model->mesh_faceadr[p_mesh_id]];
    const int vertex_count = p_model->mesh_vertnum[p_mesh_id];
    const int normal_count = p_model->mesh_normalnum[p_mesh_id];

    // The first vertex_count vertices are MuJoCo's, in MuJoCo's order. Turning
    // the mesh back into MuJoCo's form (MujocoGeom::mesh_to_mujoco) numbers
    // positions in order of first appearance, so it gives MuJoCo the same list
    // back, which keeps the convex hull, and so contacts, the same. For smooth
    // shading Godot wants one normal per vertex: a corner whose normal differs
    // from the first one seen at its vertex gets a copy, after those.
    PackedVector3Array godot_vertices;
    PackedVector3Array godot_normals;
    godot_vertices.resize(vertex_count);
    godot_normals.resize(vertex_count);
    for (int v = 0; v < vertex_count; v++) {
        const mjtNum vertex[3] = { vertices[3 * v], vertices[3 * v + 1], vertices[3 * v + 2] };
        godot_vertices[v] = mujoco_convert::to_godot(vertex);
        godot_normals[v] = Vector3(0, 1, 0);
    }
    const auto godot_normal = [&](int p_normal) {
        if (p_normal < 0 || p_normal >= normal_count) {
            return Vector3(0, 1, 0);
        }
        const mjtNum normal[3] = { normals[3 * p_normal], normals[3 * p_normal + 1], normals[3 * p_normal + 2] };
        return mujoco_convert::to_godot(normal).normalized();
    };
    std::vector<int> first_normal(size_t(vertex_count), -1);
    std::map<std::pair<int, int>, int> copies;
    PackedInt32Array indices;
    for (int f = 0; f < p_model->mesh_facenum[p_mesh_id]; f++) {
        // MuJoCo's faces are counterclockwise seen from outside, Godot's clockwise.
        for (const int k : { 0, 2, 1 }) {
            const int v = faces[3 * f + k];
            const int n = face_normals[3 * f + k];
            ERR_CONTINUE(v < 0 || v >= vertex_count);
            int index = v;
            if (first_normal[v] < 0) {
                first_normal[v] = n;
                godot_normals[v] = godot_normal(n);
            } else if (first_normal[v] != n) {
                const auto copy = copies.emplace(std::make_pair(v, n), int(godot_vertices.size()));
                if (copy.second) {
                    godot_vertices.push_back(godot_vertices[v]);
                    godot_normals.push_back(godot_normal(n));
                }
                index = copy.first->second;
            }
            indices.push_back(index);
        }
    }

    Array arrays;
    arrays.resize(Mesh::ARRAY_MAX);
    arrays[Mesh::ARRAY_VERTEX] = godot_vertices;
    arrays[Mesh::ARRAY_NORMAL] = godot_normals;
    arrays[Mesh::ARRAY_INDEX] = indices;
    Ref<ArrayMesh> mesh;
    mesh.instantiate();
    mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arrays);
    // MuJoCo keeps vertices that share a position (an OBJ file's often do), so
    // turning this back into MuJoCo's form can't merge by position. The mesh
    // says which vertices are MuJoCo's and which are only shading copies; see
    // MujocoGeom::mesh_to_mujoco.
    PackedInt32Array copy_of;
    copy_of.resize(int64_t(copies.size()));
    for (const auto &copy : copies) {
        copy_of[copy.second - vertex_count] = copy.first.first;
    }
    mesh->set_meta(MujocoGeom::MUJOCO_VERTEX_COUNT_META, vertex_count);
    mesh->set_meta(MujocoGeom::SHADING_COPY_OF_META, copy_of);
    // MuJoCo names a mesh after its file if the MJCF doesn't name it.
    const char *name = mj_id2name(p_model, mjOBJ_MESH, p_mesh_id);
    mesh->set_name(name && name[0] ? String::utf8(name) : String("mesh") + itos(p_mesh_id));
    meshes[p_mesh_id] = mesh;
    return mesh;
}

Error MujocoImporter::save_meshes(const String &p_directory)
{
    if (!has_meshes()) {
        return OK; // nothing to save, and no folder to make
    }
    Error result = DirAccess::make_dir_recursive_absolute(p_directory);
    ERR_FAIL_COND_V_MSG(result != OK, result, String("Could not create ") + p_directory);
    for (const Ref<ArrayMesh> &mesh : meshes) {
        if (mesh.is_null()) {
            continue;
        }
        // Named after the mesh; numbered if that file exists already.
        const String base = mesh->get_name().validate_filename();
        String path = p_directory.path_join(base + String(".res"));
        for (int i = 2; FileAccess::file_exists(path); i++) {
            path = p_directory.path_join(base + String("_") + itos(i) + String(".res"));
        }
        const Error saved = ResourceSaver::get_singleton()->save(mesh, path);
        if (saved != OK) {
            ERR_PRINT(String("Could not save ") + path);
            result = saved;
            continue;
        }
        // From now on the mesh is that file, so a scene that uses it refers
        // to the file instead of embedding a copy.
        mesh->take_over_path(path);
    }
    return result;
}

bool MujocoImporter::has_meshes() const
{
    for (const Ref<ArrayMesh> &mesh : meshes) {
        if (mesh.is_valid()) {
            return true;
        }
    }
    return false;
}

// ---- Everything else in the file ----

void MujocoImporter::report_other_elements(mjSpec *p_spec)
{
    // Kinds of element there is no node for yet.
    struct Kind {
        mjtObj type;
        const char *singular;
        const char *plural;
    };
    const Kind kinds[] = {
        { mjOBJ_SITE, "site", "sites" },
        { mjOBJ_CAMERA, "camera", "cameras" },
        { mjOBJ_LIGHT, "light", "lights" },
        { mjOBJ_HFIELD, "height field", "height fields" },
        { mjOBJ_TEXTURE, "texture", "textures" },
        { mjOBJ_MATERIAL, "material", "materials" },
        { mjOBJ_PAIR, "contact pair", "contact pairs" },
        { mjOBJ_EXCLUDE, "contact exclusion", "contact exclusions" },
        { mjOBJ_EQUALITY, "equality constraint", "equality constraints" },
        { mjOBJ_TENDON, "tendon", "tendons" },
        { mjOBJ_ACTUATOR, "actuator", "actuators" },
        { mjOBJ_SENSOR, "sensor", "sensors" },
        { mjOBJ_KEY, "keyframe", "keyframes" },
        { mjOBJ_FLEX, "flexible body", "flexible bodies" },
        { mjOBJ_SKIN, "skin", "skins" },
    };
    for (const Kind &kind : kinds) {
        int count = 0;
        for (mjsElement *e = mjs_firstElement(p_spec, kind.type); e; e = mjs_nextElement(p_spec, e)) {
            count++;
        }
        if (count > 0) {
            add_report("skipped_element", "", itos(count) + String(" ") + (count == 1 ? kind.singular : kind.plural)
                    + String(count == 1 ? " was" : " were") + String(" skipped: not supported yet."));
        }
    }

    // Compiler settings that change masses after the fact.
    if (p_spec->compiler.settotalmass > 0 || p_spec->compiler.boundmass > 0 || p_spec->compiler.boundinertia > 0) {
        add_report("skipped_attribute", "", "The compiler's mass adjustments (settotalmass, boundmass, boundinertia) are not supported; masses will differ.");
    }
    // Geom groups aren't imported, so every geom counts towards its body's mass.
    if (p_spec->compiler.inertiagrouprange[0] != 0 || p_spec->compiler.inertiagrouprange[1] != mjNGROUP - 1) {
        add_report("skipped_attribute", "", "The compiler's inertiagrouprange is not supported: every geom counts towards its body's mass, and masses may differ.");
    }
}

// ---- Verification ----

// How many timesteps both models are simulated for.
static const int VERIFY_STEPS = 200;

Array MujocoImporter::verify_file(MujocoWorld *p_world, const String &p_path)
{
    const String path = ProjectSettings::get_singleton()->globalize_path(p_path);
    char parse_error[1024] = "";
    mjSpec *spec = mj_parseXML(path.utf8().get_data(), nullptr, parse_error, sizeof(parse_error));
    return verify(p_world, spec, String::utf8(parse_error));
}

Array MujocoImporter::verify_string(MujocoWorld *p_world, const String &p_xml)
{
    char parse_error[1024] = "";
    mjSpec *spec = mj_parseXMLString(p_xml.utf8().get_data(), nullptr, parse_error, sizeof(parse_error));
    return verify(p_world, spec, String::utf8(parse_error));
}

// Takes ownership of p_spec, which is null if the MJCF couldn't be read.
Array MujocoImporter::verify(MujocoWorld *p_world, mjSpec *p_spec, const String &p_parse_error)
{
    // A problem with making the check, reported in the same form as a difference.
    const auto failure = [](const String &p_message) {
        Dictionary entry;
        entry["field"] = "error";
        entry["message"] = p_message;
        entry["count"] = 0;
        entry["max_difference"] = 0.0;
        Array result;
        result.push_back(entry);
        return result;
    };

    if (!p_spec) {
        return failure(String("Could not read the original MJCF: ") + p_parse_error);
    }
    mjModel *original = mj_compile(p_spec, nullptr);
    if (!original) {
        const String message = String("The original MJCF does not compile: ") + String::utf8(mjs_getError(p_spec));
        mj_deleteSpec(p_spec);
        return failure(message);
    }

    Array differences;
    if (!p_world || !p_world->get_model()) {
        differences = failure("The world to verify has no compiled model. Add it to the scene tree first.");
    } else {
        differences = mujoco_compare_models(original, p_world->get_model(), VERIFY_STEPS);
    }

    mj_deleteModel(original);
    mj_deleteSpec(p_spec);
    return differences;
}

String MujocoImporter::differences_to_text(const Array &p_differences)
{
    if (p_differences.is_empty()) {
        return "No differences.";
    }
    String text;
    for (int i = 0; i < p_differences.size(); i++) {
        const Dictionary entry = p_differences[i];
        text += String(entry["field"]) + String(": ") + String(entry["message"]) + String("\n");
    }
    return text;
}
