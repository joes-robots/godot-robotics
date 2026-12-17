#include "mujoco_geom.h"

#include <array>
#include <cmath>
#include <map>
#include <vector>

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/box_mesh.hpp>
#include <godot_cpp/classes/capsule_mesh.hpp>
#include <godot_cpp/classes/cylinder_mesh.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/classes/plane_mesh.hpp>
#include <godot_cpp/classes/sphere_mesh.hpp>
#include <godot_cpp/classes/standard_material3d.hpp>
#include <godot_cpp/variant/callable_method_pointer.hpp>

#include "mujoco_convert.h"
#include "mujoco_joint.h"
#include "mujoco_world.h"

using namespace godot;

namespace {

// Indices into ATTRIBUTES below. The two must stay in the same order.
enum Attribute {
    SHAPE,
    // Size. MuJoCo has one "size" of three numbers whose meaning depends on the
    // shape. Here each meaning is its own attribute, and only the ones the
    // current shape uses are shown.
    RADIUS,
    HALF_LENGTH,
    HALF_EXTENTS,
    RADII,
    PLANE_HALF_SIZE,
    GRID_SPACING,
    // The mesh shape's. MJCF keeps these on a separate <mesh> asset; here they
    // are on the geom, and geoms that agree on all three share one asset.
    MESH,
    MESH_INERTIA,
    MAX_HULL_VERTICES,
    COLOR,
    DENSITY,
    MASS,
    FRICTION_SLIDING,
    FRICTION_TORSIONAL,
    FRICTION_ROLLING,
    CONTYPE,
    CONAFFINITY,
    ATTRIBUTE_COUNT,
};

const MujocoAttribute ATTRIBUTES[] = {
    { "shape", Variant::INT, PROPERTY_HINT_ENUM, "Plane:0,Sphere:2,Capsule:3,Ellipsoid:4,Cylinder:5,Box:6,Mesh:7" },
    { "radius", Variant::FLOAT, PROPERTY_HINT_NONE, "" },
    { "half_length", Variant::FLOAT, PROPERTY_HINT_NONE, "" },
    { "half_extents", Variant::VECTOR3, PROPERTY_HINT_NONE, "" },
    { "radii", Variant::VECTOR3, PROPERTY_HINT_NONE, "" },
    { "plane_half_size", Variant::VECTOR2, PROPERTY_HINT_NONE, "" },
    { "grid_spacing", Variant::FLOAT, PROPERTY_HINT_NONE, "" },
    { "mesh", Variant::OBJECT, PROPERTY_HINT_RESOURCE_TYPE, "Mesh" },
    { "mesh_inertia", Variant::INT, PROPERTY_HINT_ENUM, "Convex:0,Exact:1,Legacy:2,Shell:3" },
    { "max_hull_vertices", Variant::INT, PROPERTY_HINT_NONE, "" },
    { "color", Variant::COLOR, PROPERTY_HINT_NONE, "" },
    { "density", Variant::FLOAT, PROPERTY_HINT_NONE, "" },
    { "mass", Variant::FLOAT, PROPERTY_HINT_NONE, "" },
    { "friction_sliding", Variant::FLOAT, PROPERTY_HINT_NONE, "" },
    { "friction_torsional", Variant::FLOAT, PROPERTY_HINT_NONE, "" },
    { "friction_rolling", Variant::FLOAT, PROPERTY_HINT_NONE, "" },
    { "contype", Variant::INT, PROPERTY_HINT_LAYERS_3D_PHYSICS, "" },
    { "conaffinity", Variant::INT, PROPERTY_HINT_LAYERS_3D_PHYSICS, "" },
};

static_assert(sizeof(ATTRIBUTES) / sizeof(ATTRIBUTES[0]) == ATTRIBUTE_COUNT, "ATTRIBUTES and enum Attribute must match");

// The enum hint above spells out MuJoCo's values.
static_assert(mjGEOM_PLANE == 0 && mjGEOM_SPHERE == 2 && mjGEOM_CAPSULE == 3 && mjGEOM_ELLIPSOID == 4 && mjGEOM_CYLINDER == 5 && mjGEOM_BOX == 6 && mjGEOM_MESH == 7);
static_assert(mjMESH_INERTIA_CONVEX == 0 && mjMESH_INERTIA_EXACT == 1 && mjMESH_INERTIA_LEGACY == 2 && mjMESH_INERTIA_SHELL == 3);

bool is_size_attribute(int p_index) {
    return p_index >= RADIUS && p_index <= GRID_SPACING;
}

bool is_mesh_attribute(int p_index) {
    return p_index >= MESH && p_index <= MAX_HULL_VERTICES;
}

// Marks a MuJoCo mesh asset with the Godot Mesh it was made from, so that geoms
// sharing a Mesh resource can share the asset.
const char *const MESH_USER_KEY = "godot_mesh";

// How large an infinite plane (half-size 0) is drawn, in meters across.
const float INFINITE_PLANE_DRAWN_SIZE = 200.0f;

} // namespace

void MujocoGeom::_bind_methods()
{
    BIND_ENUM_CONSTANT(SHAPE_PLANE);
    BIND_ENUM_CONSTANT(SHAPE_SPHERE);
    BIND_ENUM_CONSTANT(SHAPE_CAPSULE);
    BIND_ENUM_CONSTANT(SHAPE_ELLIPSOID);
    BIND_ENUM_CONSTANT(SHAPE_CYLINDER);
    BIND_ENUM_CONSTANT(SHAPE_BOX);
    BIND_ENUM_CONSTANT(SHAPE_MESH);

    ClassDB::bind_method(D_METHOD("set_draw_shape", "draw_shape"), &MujocoGeom::set_draw_shape);
    ClassDB::bind_method(D_METHOD("get_draw_shape"), &MujocoGeom::get_draw_shape);
    ADD_PROPERTY(PropertyInfo(Variant::BOOL, "draw_shape"), "set_draw_shape", "get_draw_shape");
}

// Lists the attributes here, so the inspector shows them under "MujocoGeom".
void MujocoGeom::_get_property_list(List<PropertyInfo> *r_list) const
{
    get_attribute_property_list(r_list);
}

const MujocoAttribute *MujocoGeom::get_attribute_table(int &r_count) const
{
    r_count = ATTRIBUTE_COUNT;
    return ATTRIBUTES;
}

// Which size attributes each shape uses:
//
//                     sphere  capsule  cylinder  box  ellipsoid  plane
//   radius             yes     yes      yes       -    -          -
//   half_length        -       yes      yes       -    -          -
//   half_extents       -       -        -         yes  -          -
//   radii              -       -        -         -    yes        -
//   plane_half_size    -       -        -         -    -          yes
//   grid_spacing       -       -        -         -    -          yes
//
// mesh, mesh_inertia and max_hull_vertices apply to the mesh shape only.
// Every other attribute applies to every shape.
bool MujocoGeom::applies(int p_index) const
{
    const int shape = get_attribute(SHAPE);
    switch (p_index) {
        case RADIUS:
            return shape == SHAPE_SPHERE || shape == SHAPE_CAPSULE || shape == SHAPE_CYLINDER;
        case HALF_LENGTH:
            return shape == SHAPE_CAPSULE || shape == SHAPE_CYLINDER;
        case HALF_EXTENTS:
            return shape == SHAPE_BOX;
        case RADII:
            return shape == SHAPE_ELLIPSOID;
        case PLANE_HALF_SIZE:
        case GRID_SPACING:
            return shape == SHAPE_PLANE;
        case MESH:
        case MESH_INERTIA:
        case MAX_HULL_VERTICES:
            return shape == SHAPE_MESH;
    }
    return true;
}

// Size and mesh attributes of other shapes are hidden, not grayed out: they are
// alternatives to one another, and listing them all would bury the ones in use.
// A class shows them all: it may be used by geoms of any shape.
void MujocoGeom::customize_attribute_property(int p_index, PropertyInfo &r_property) const
{
    if (!applies(p_index) && !is_class_section()) {
        r_property.usage = PROPERTY_USAGE_NONE;
    }
}

// Changing the shape changes which size attributes are shown.
bool MujocoGeom::changes_attribute_presentation(int p_index) const
{
    return p_index == SHAPE;
}

// Where each size attribute sits in MuJoCo's size[3]:
//
//   sphere             size = (radius)
//   capsule, cylinder  size = (radius, half_length)
//   box                size = half-extents along MuJoCo's x, y, z
//   ellipsoid          size = radii along MuJoCo's x, y, z
//   plane              size = (half-size x, half-size y, grid spacing)
//
// MuJoCo's y is Godot's depth (z) and MuJoCo's z is Godot's up (y), so a box's
// half_extents and an ellipsoid's radii (given along Godot's axes) have their
// y and z swapped. An extent has no direction, so there is no sign change.
Variant MujocoGeom::read(const mjsGeom &p_geom, int p_index)
{
    switch (p_index) {
        case SHAPE:
            return int(p_geom.type);
        case RADIUS:
            return p_geom.size[0];
        case HALF_LENGTH:
            return p_geom.size[1];
        case HALF_EXTENTS:
        case RADII:
            return Vector3(p_geom.size[0], p_geom.size[2], p_geom.size[1]);
        case PLANE_HALF_SIZE:
            return Vector2(p_geom.size[0], p_geom.size[1]);
        case GRID_SPACING:
            return p_geom.size[2];
        case COLOR:
            return Color(p_geom.rgba[0], p_geom.rgba[1], p_geom.rgba[2], p_geom.rgba[3]);
        case DENSITY:
            return p_geom.density;
        case MASS:
            // MuJoCo marks "no mass given, use density" with NaN. Show that as -1.
            return std::isnan(p_geom.mass) ? -1.0 : p_geom.mass;
        case FRICTION_SLIDING:
            return p_geom.friction[0];
        case FRICTION_TORSIONAL:
            return p_geom.friction[1];
        case FRICTION_ROLLING:
            return p_geom.friction[2];
        case CONTYPE:
            return p_geom.contype;
        case CONAFFINITY:
            return p_geom.conaffinity;
    }
    return Variant();
}

void MujocoGeom::write(mjsGeom &r_geom, int p_index, const Variant &p_value)
{
    switch (p_index) {
        case SHAPE:
            r_geom.type = mjtGeom(int(p_value));
            break;
        case RADIUS:
            r_geom.size[0] = p_value;
            break;
        case HALF_LENGTH:
            r_geom.size[1] = p_value;
            break;
        case HALF_EXTENTS:
        case RADII: {
            const Vector3 extents = p_value;
            r_geom.size[0] = extents.x;
            r_geom.size[1] = extents.z;
            r_geom.size[2] = extents.y;
        } break;
        case PLANE_HALF_SIZE: {
            const Vector2 half_size = p_value;
            r_geom.size[0] = half_size.x;
            r_geom.size[1] = half_size.y;
        } break;
        case GRID_SPACING:
            r_geom.size[2] = p_value;
            break;
        case COLOR: {
            const Color color = p_value;
            r_geom.rgba[0] = color.r;
            r_geom.rgba[1] = color.g;
            r_geom.rgba[2] = color.b;
            r_geom.rgba[3] = color.a;
        } break;
        case DENSITY:
            r_geom.density = p_value;
            break;
        case MASS: {
            const double mass = p_value;
            r_geom.mass = mass < 0 ? std::nan("") : mass;
        } break;
        case FRICTION_SLIDING:
            r_geom.friction[0] = p_value;
            break;
        case FRICTION_TORSIONAL:
            r_geom.friction[1] = p_value;
            break;
        case FRICTION_ROLLING:
            r_geom.friction[2] = p_value;
            break;
        case CONTYPE:
            r_geom.contype = p_value;
            break;
        case CONAFFINITY:
            r_geom.conaffinity = p_value;
            break;
    }
}

// An attribute that isn't overridden has MuJoCo's built-in default, read from a
// geom spec that MuJoCo itself fills in. The size attributes are the exception:
// MuJoCo's default size is 0, which it refuses to compile, so a new geom would
// be an error until it was sized. These defaults make a new geom of any shape
// valid as it is.
Variant MujocoGeom::get_inherited_value(int p_index) const
{
    switch (p_index) {
        case RADIUS:
            return 0.5;
        case HALF_LENGTH:
            return 0.5;
        case HALF_EXTENTS:
        case RADII:
            return Vector3(0.5, 0.5, 0.5);
        case PLANE_HALF_SIZE:
            return Vector2(0, 0); // infinite
        case GRID_SPACING:
            return 1.0;
        case MESH:
            return Variant(); // none until one is given
        case MESH_INERTIA:
        case MAX_HULL_VERTICES: {
            mjsMesh mesh_defaults;
            mjs_defaultMesh(&mesh_defaults);
            return p_index == MESH_INERTIA ? int(mesh_defaults.inertia) : mesh_defaults.maxhullvert;
        }
    }
    mjsGeom defaults;
    mjs_defaultGeom(&defaults);
    return read(defaults, p_index);
}

// ---- Meshes ----

void MujocoGeom::mesh_to_mujoco(const Ref<Mesh> &p_mesh, std::vector<float> &r_vertices, std::vector<int> &r_faces)
{
    r_vertices.clear();
    r_faces.clear();
    if (p_mesh.is_null()) {
        return;
    }

    // A mesh the importer made: MuJoCo's own vertices, then shading copies.
    if (p_mesh->has_meta(MUJOCO_VERTEX_COUNT_META) && p_mesh->get_surface_count() == 1) {
        const int count = p_mesh->get_meta(MUJOCO_VERTEX_COUNT_META);
        const PackedInt32Array copy_of = p_mesh->get_meta(SHADING_COPY_OF_META, PackedInt32Array());
        const Array arrays = p_mesh->surface_get_arrays(0);
        const PackedVector3Array vertices = arrays[Mesh::ARRAY_VERTEX];
        const PackedInt32Array indices = arrays[Mesh::ARRAY_INDEX];
        // Only if it still has the shape the marks describe; an edited mesh
        // is treated like any other.
        if (count >= 0 && vertices.size() == count + copy_of.size() && indices.size() % 3 == 0) {
            for (int i = 0; i < count; i++) {
                const Vector3 vertex = vertices[i];
                r_vertices.insert(r_vertices.end(), { vertex.x, -vertex.z, vertex.y }); // Godot (x, y, z) is MuJoCo (x, -z, y)
            }
            const auto number = [&](int p_index) { return p_index < count ? p_index : copy_of[p_index - count]; };
            bool valid = true;
            for (int64_t c = 0; valid && c < indices.size(); c += 3) {
                valid = indices[c] >= 0 && indices[c + 1] >= 0 && indices[c + 2] >= 0
                        && indices[c] < vertices.size() && indices[c + 1] < vertices.size() && indices[c + 2] < vertices.size();
                if (valid) {
                    // Clockwise (Godot) to counterclockwise (MuJoCo).
                    r_faces.insert(r_faces.end(), { number(indices[c]), number(indices[c + 2]), number(indices[c + 1]) });
                }
            }
            if (valid) {
                return;
            }
            r_vertices.clear();
            r_faces.clear();
        }
    }

    // Godot keeps a copy of a vertex for every face whose normal or texture
    // coordinates differ at it; MuJoCo wants each position once. Positions are
    // numbered in the order they first appear, which keeps the order of a mesh
    // that has no copies (as the importer makes them).
    std::map<std::array<float, 3>, int> index_of;
    const ArrayMesh *array_mesh = Object::cast_to<ArrayMesh>(p_mesh.ptr());
    for (int32_t surface = 0; surface < p_mesh->get_surface_count(); surface++) {
        // Lines and points have no volume. Meshes other than ArrayMesh (the
        // primitive meshes) are always triangles.
        if (array_mesh && array_mesh->surface_get_primitive_type(surface) != Mesh::PRIMITIVE_TRIANGLES) {
            continue;
        }
        const Array arrays = p_mesh->surface_get_arrays(surface);
        const PackedVector3Array vertices = arrays[Mesh::ARRAY_VERTEX];
        const PackedInt32Array indices = arrays[Mesh::ARRAY_INDEX];
        std::vector<int> number(size_t(vertices.size()));
        for (int64_t i = 0; i < vertices.size(); i++) {
            const Vector3 vertex = vertices[i];
            const std::array<float, 3> position = { vertex.x, -vertex.z, vertex.y }; // Godot (x, y, z) is MuJoCo (x, -z, y)
            const auto inserted = index_of.emplace(position, int(index_of.size()));
            if (inserted.second) {
                r_vertices.insert(r_vertices.end(), position.begin(), position.end());
            }
            number[size_t(i)] = inserted.first->second;
        }
        // Without an index array, every three vertices make a triangle.
        const int64_t corners = indices.is_empty() ? vertices.size() : indices.size();
        for (int64_t c = 0; c + 2 < corners; c += 3) {
            int corner[3];
            bool valid = true;
            for (int k = 0; k < 3; k++) {
                const int64_t index = indices.is_empty() ? c + k : indices[c + k];
                valid = valid && index >= 0 && index < vertices.size();
                corner[k] = valid ? number[size_t(index)] : -1;
            }
            // Merging copies can leave a triangle with two corners in one place.
            if (!valid || corner[0] == corner[1] || corner[1] == corner[2] || corner[0] == corner[2]) {
                continue;
            }
            // Seen from outside, Godot's triangles go clockwise and MuJoCo's
            // counterclockwise.
            r_faces.push_back(corner[0]);
            r_faces.push_back(corner[2]);
            r_faces.push_back(corner[1]);
        }
    }
}

String MujocoGeom::add_mesh_asset(mjSpec *p_spec) const
{
    const Ref<Mesh> mesh = get_attribute(MESH);
    if (mesh.is_null()) {
        return String();
    }
    const mjtMeshInertia inertia = mjtMeshInertia(int(get_attribute(MESH_INERTIA)));
    const int max_hull_vertices = get_attribute(MAX_HULL_VERTICES);

    // A geom with the same mesh and the same settings already made an asset.
    for (mjsElement *e = mjs_firstElement(p_spec, mjOBJ_MESH); e; e = mjs_nextElement(p_spec, e)) {
        const mjsMesh *asset = mjs_asMesh(e);
        if (mjs_getUserValue(e, MESH_USER_KEY) == mesh.ptr() && asset->inertia == inertia && asset->maxhullvert == max_hull_vertices) {
            return String::utf8(mjs_getString(mjs_getName(e)));
        }
    }

    std::vector<float> vertices;
    std::vector<int> faces;
    mesh_to_mujoco(mesh, vertices, faces);
    if (faces.empty()) {
        return String();
    }

    // A readable name: the mesh's own, else its file's, else this geom's.
    // Numbered if another asset has it already.
    String base = mesh->get_name();
    const String path = mesh->get_path();
    if (base.is_empty() && !path.is_empty() && !path.contains("::")) {
        base = path.get_file().get_basename();
    }
    if (base.is_empty()) {
        base = get_mujoco_name();
    }
    String name = base;
    for (int i = 2; mjs_findElement(p_spec, mjOBJ_MESH, name.utf8().get_data()); i++) {
        name = base + String("_") + itos(i);
    }

    mjsMesh *asset = mjs_addMesh(p_spec, nullptr);
    mjs_setName(asset->element, name.utf8().get_data());
    mjs_setFloat(asset->uservert, vertices.data(), int(vertices.size()));
    mjs_setInt(asset->userface, faces.data(), int(faces.size()));
    asset->inertia = inertia;
    asset->maxhullvert = max_hull_vertices;
    mjs_setUserValue(asset->element, MESH_USER_KEY, mesh.ptr());
    return name;
}

PackedStringArray MujocoGeom::_get_configuration_warnings() const
{
    PackedStringArray warnings = MujocoElement::_get_configuration_warnings();
    if (int(get_attribute(SHAPE)) == SHAPE_MESH) {
        const Ref<Mesh> mesh = get_attribute(MESH);
        std::vector<float> vertices;
        std::vector<int> faces;
        mesh_to_mujoco(mesh, vertices, faces);
        if (mesh.is_null()) {
            warnings.push_back("The Mesh shape needs a mesh. Until it has one, this geom is left out of the simulation.");
        } else if (faces.empty()) {
            warnings.push_back("The mesh has no triangles, so this geom is left out of the simulation.");
        }
    }
    return warnings;
}

// Editing the Mesh resource itself (a BoxMesh's size, say) changes the model
// just as changing the attribute does, so the geom listens for it.
void MujocoGeom::watch_mesh()
{
    const Ref<Mesh> mesh = int(get_attribute(SHAPE)) == SHAPE_MESH ? Ref<Mesh>(get_attribute(MESH)) : Ref<Mesh>();
    if (mesh == watched_mesh) {
        return;
    }
    const Callable on_changed = callable_mp(this, &MujocoGeom::mesh_changed);
    if (watched_mesh.is_valid() && watched_mesh->is_connected("changed", on_changed)) {
        watched_mesh->disconnect("changed", on_changed);
    }
    watched_mesh = mesh;
    if (watched_mesh.is_valid()) {
        watched_mesh->connect("changed", on_changed);
    }
}

void MujocoGeom::mesh_changed()
{
    request_recompile();
    update_visual();
    update_configuration_warnings();
}

mjsBody *MujocoGeom::add_to_spec(mjSpec *p_spec, mjsBody *p_body, const Transform3D &p_transform) const
{
    // A mesh geom needs its mesh as an asset first. Without triangles there is
    // nothing to simulate, and the geom is left out (the editor warns).
    String mesh_name;
    if (int(get_attribute(SHAPE)) == SHAPE_MESH) {
        mesh_name = add_mesh_asset(p_spec);
        if (mesh_name.is_empty()) {
            return nullptr;
        }
    }

    // The new geom starts with its class's values for everything (or MuJoCo's
    // built-in defaults, without classes).
    mjsGeom *geom = mjs_addGeom(p_body, get_spec_class(p_spec));
    mjs_setName(geom->element, get_mujoco_name().utf8().get_data());
    // For a mesh, this places the mesh's own origin and axes (those of its
    // vertices); MuJoCo moves the compiled geom to the mesh's center of mass.
    mujoco_convert::to_mujoco(p_transform, geom->pos, geom->quat);
    if (!mesh_name.is_empty()) {
        mjs_setString(geom->meshname, mesh_name.utf8().get_data());
    }

    for (int i = 0; i < ATTRIBUTE_COUNT; i++) {
        if (!applies(i) || is_mesh_attribute(i)) {
            continue; // a size attribute of some other shape, or the mesh's (on the asset)
        }
        if (is_size_attribute(i)) {
            // Our size defaults differ from MuJoCo's, so the size in effect is
            // always written, overridden or not.
            write(*geom, i, get_attribute(i));
            continue;
        }
        // For everything else only overrides are written.
        Variant value;
        if (get_override(i, value)) {
            write(*geom, i, value);
        }
    }

    // A geom can't contain other elements.
    return nullptr;
}

// A class's geom values, into a MuJoCo class: its own values only; the rest it
// has from its parent class already.
void MujocoGeom::write_class_values(mjsDefault *p_default) const
{
    for (int i = 0; i < ATTRIBUTE_COUNT; i++) {
        Variant value;
        if (get_override(i, value)) {
            write(*p_default->geom, i, value); // the mesh attributes are on the asset, so nothing
        }
    }
}

// Only what the class changes from its parent is set, compared in MuJoCo's own
// terms: a class that leaves the size at MuJoCo's 0 sets nothing, so a geom of
// that class keeps our size defaults and still compiles.
void MujocoGeom::import_class_values(const mjsDefault *p_class, const mjsDefault *p_parent, bool p_degrees)
{
    mjsGeom built_in;
    mjs_defaultGeom(&built_in);
    const mjsGeom &parent = p_parent ? *p_parent->geom : built_in;
    for (int i = 0; i < ATTRIBUTE_COUNT; i++) {
        // MuJoCo's one size array reads as every shape's size fields; only
        // those of the class's own shape (set first, as SHAPE comes first) are
        // taken. A geom of another shape gets its own sizes from the importer.
        if (is_size_attribute(i) && !applies(i)) {
            continue;
        }
        const Variant value = read(*p_class->geom, i);
        if (value.get_type() != Variant::NIL && value != read(parent, i)) {
            set(get_attribute_name(i), value);
        }
    }
}

// ---- Drawing ----

// A Godot mesh in the form of this geom. Godot's primitive meshes take full
// sizes where MuJoCo's sizes are half-sizes, hence the doubling. They also
// already point the right way: capsules and cylinders run along y, and a plane
// faces +y. A mesh geom is its mesh. (MuJoCo collides with that mesh's convex
// hull, which is what makes a concave mesh behave as if it were filled in.)
Ref<Mesh> MujocoGeom::get_shape_mesh() const
{
    const float radius = get_attribute(RADIUS);
    const float half_length = get_attribute(HALF_LENGTH);

    switch (int(get_attribute(SHAPE))) {
        case SHAPE_SPHERE: {
            Ref<SphereMesh> mesh;
            mesh.instantiate();
            mesh->set_radius(radius);
            mesh->set_height(2 * radius);
            return mesh;
        }
        case SHAPE_CAPSULE: {
            Ref<CapsuleMesh> mesh;
            mesh.instantiate();
            mesh->set_radius(radius);
            // MuJoCo's half-length is of the cylindrical part only; Godot's
            // height includes the two rounded caps.
            mesh->set_height(2 * half_length + 2 * radius);
            return mesh;
        }
        case SHAPE_CYLINDER: {
            Ref<CylinderMesh> mesh;
            mesh.instantiate();
            mesh->set_top_radius(radius);
            mesh->set_bottom_radius(radius);
            mesh->set_height(2 * half_length);
            return mesh;
        }
        case SHAPE_BOX: {
            Ref<BoxMesh> mesh;
            mesh.instantiate();
            mesh->set_size(2 * Vector3(get_attribute(HALF_EXTENTS)));
            return mesh;
        }
        case SHAPE_ELLIPSOID: {
            // Godot has no ellipsoid mesh: stretch a unit sphere. Normals stretch
            // the other way (by the inverse of the scale) to stay perpendicular
            // to the surface.
            const Vector3 radii = get_attribute(RADII);
            Ref<SphereMesh> sphere;
            sphere.instantiate();
            sphere->set_radius(1.0f);
            sphere->set_height(2.0f);
            Array arrays = sphere->get_mesh_arrays();
            PackedVector3Array vertices = arrays[Mesh::ARRAY_VERTEX];
            PackedVector3Array normals = arrays[Mesh::ARRAY_NORMAL];
            for (int64_t i = 0; i < vertices.size(); i++) {
                vertices[i] = vertices[i] * radii;
                normals[i] = (normals[i] / radii).normalized();
            }
            arrays[Mesh::ARRAY_VERTEX] = vertices;
            arrays[Mesh::ARRAY_NORMAL] = normals;
            // The sphere's tangents no longer fit the stretched surface.
            arrays[Mesh::ARRAY_TANGENT] = Variant();
            Ref<ArrayMesh> mesh;
            mesh.instantiate();
            mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arrays);
            return mesh;
        }
        case SHAPE_MESH:
            return get_attribute(MESH);
        case SHAPE_PLANE: {
            Ref<PlaneMesh> mesh;
            mesh.instantiate();
            const Vector2 half_size = get_attribute(PLANE_HALF_SIZE);
            const float width = half_size.x > 0 ? 2 * half_size.x : INFINITE_PLANE_DRAWN_SIZE;
            const float depth = half_size.y > 0 ? 2 * half_size.y : INFINITE_PLANE_DRAWN_SIZE;
            mesh->set_size(Vector2(width, depth));
            return mesh;
        }
    }
    // A shape this class doesn't draw.
    return Ref<Mesh>();
}

// The radius of a sphere around the geom's own origin that contains it.
// Planes, which may be infinite, report 0.
float MujocoGeom::get_bounding_radius() const
{
    const float radius = get_attribute(RADIUS);
    const float half_length = get_attribute(HALF_LENGTH);
    switch (int(get_attribute(SHAPE))) {
        case SHAPE_SPHERE:
            return radius;
        case SHAPE_CAPSULE:
            return half_length + radius;
        case SHAPE_CYLINDER:
            return Vector2(radius, half_length).length();
        case SHAPE_BOX:
            return Vector3(get_attribute(HALF_EXTENTS)).length();
        case SHAPE_ELLIPSOID: {
            const Vector3 radii = get_attribute(RADII);
            return MAX(radii.x, MAX(radii.y, radii.z));
        }
        case SHAPE_MESH: {
            const Ref<Mesh> mesh = get_attribute(MESH);
            if (mesh.is_null()) {
                return 0.0f;
            }
            // The farthest corner of the mesh's bounding box.
            const AABB box = mesh->get_aabb();
            float farthest = 0.0f;
            for (int i = 0; i < 8; i++) {
                farthest = MAX(farthest, box.get_endpoint(i).length());
            }
            return farthest;
        }
    }
    return 0.0f;
}

void MujocoGeom::update_visual()
{
    // In the editor, also rebuild what a click on this geom is tested against
    // (see MujocoGeomGizmoPlugin). Does nothing in a running game.
    update_gizmos();
    // Joints on the same body size their gizmos by this geom.
    if (const Node *parent = get_parent()) {
        for (int i = 0; i < parent->get_child_count(); i++) {
            if (MujocoJoint *joint = Object::cast_to<MujocoJoint>(parent->get_child(i))) {
                joint->update_gizmos();
            }
        }
    }

    if (!draw_shape) {
        if (visual) {
            visual->queue_free();
            visual = nullptr;
        }
        return;
    }

    if (!visual) {
        // Created the first time the geom is in the tree, then kept.
        if (!is_inside_tree()) {
            return;
        }
        visual = memnew(MeshInstance3D);
        // An internal child is left out of saved scenes, the scene tree dock,
        // and get_children(), so it stays this class's private business.
        add_child(visual, false, INTERNAL_MODE_FRONT);
    }

    visual->set_mesh(get_shape_mesh());

    const Color color = get_attribute(COLOR);
    Ref<StandardMaterial3D> material;
    material.instantiate();
    material->set_albedo(color);
    if (color.a < 1.0f) {
        material->set_transparency(BaseMaterial3D::TRANSPARENCY_ALPHA);
    }
    visual->set_material_override(material);
}

void MujocoGeom::attributes_changed()
{
    watch_mesh();
    update_visual();
    update_configuration_warnings();
}

void MujocoGeom::_notification(int p_what)
{
    if (p_what == NOTIFICATION_ENTER_TREE) {
        update_visual();
    }
}

void MujocoGeom::set_draw_shape(bool p_draw_shape)
{
    draw_shape = p_draw_shape;
    update_visual();
}

bool MujocoGeom::get_draw_shape() const
{
    return draw_shape;
}

// ---- Live attributes ----

// Friction and color are plain numbers in the compiled model. Shape, size,
// density and mass are not: they determine the body's inertia and what the
// geom collides with, which are worked out when the model is compiled.
bool MujocoGeom::write_live(int p_index, MujocoWorld &p_world) const
{
    mjModel *model = p_world.get_model();
    const int id = get_mujoco_id();

    switch (p_index) {
        case FRICTION_SLIDING:
            model->geom_friction[3 * id] = get_attribute(FRICTION_SLIDING);
            return true;
        case FRICTION_TORSIONAL:
            model->geom_friction[3 * id + 1] = get_attribute(FRICTION_TORSIONAL);
            return true;
        case FRICTION_ROLLING:
            model->geom_friction[3 * id + 2] = get_attribute(FRICTION_ROLLING);
            return true;
        case COLOR: {
            // The drawn shape is updated separately (attributes_changed); this
            // keeps the model's copy in step.
            const Color color = get_attribute(COLOR);
            model->geom_rgba[4 * id] = color.r;
            model->geom_rgba[4 * id + 1] = color.g;
            model->geom_rgba[4 * id + 2] = color.b;
            model->geom_rgba[4 * id + 3] = color.a;
            return true;
        }
    }
    return false;
}
