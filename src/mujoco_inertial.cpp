#include "mujoco_inertial.h"

#include <vector>

#include <godot_cpp/core/math.hpp>

#include "mujoco_body.h"
#include "mujoco_convert.h"
#include "mujoco_world.h"

using namespace godot;

namespace {

// Indices into ATTRIBUTES below. The two must stay in the same order.
enum Attribute {
    MASS,
    INERTIA,
    ATTRIBUTE_COUNT,
};

const MujocoAttribute ATTRIBUTES[] = {
    { "mass", Variant::FLOAT, PROPERTY_HINT_NONE, "" },
    { "inertia", Variant::VECTOR3, PROPERTY_HINT_NONE, "" },
};

static_assert(sizeof(ATTRIBUTES) / sizeof(ATTRIBUTES[0]) == ATTRIBUTE_COUNT, "ATTRIBUTES and enum Attribute must match");

// How far rounding alone can push moments past MuJoCo's limit, relative to the
// largest moment. Vector3 holds single-precision numbers (about 7 digits).
const double ROUNDING_ALLOWANCE = 1e-6;

// Moments about Godot's x, y, z are moments about MuJoCo's x, z, y: the same
// axes, listed in another order. A moment has no direction, so no sign changes.
//
// MuJoCo refuses moments where one exceeds the other two together, and checks
// that exactly. A flat plate sits exactly on that limit, and rounding to single
// precision can put it a hair over. Only then, when the excess is within
// rounding, the largest moment is lowered to the limit. A real excess is left
// for MuJoCo to report.
void to_mujoco_inertia(const Vector3 &p_inertia, mjtNum *r_inertia)
{
    r_inertia[0] = p_inertia.x;
    r_inertia[1] = p_inertia.z;
    r_inertia[2] = p_inertia.y;

    int largest = 0;
    for (int i = 1; i < 3; i++) {
        if (r_inertia[i] > r_inertia[largest]) {
            largest = i;
        }
    }
    const double others = r_inertia[(largest + 1) % 3] + r_inertia[(largest + 2) % 3];
    const double excess = r_inertia[largest] - others;
    if (excess > 0 && excess <= ROUNDING_ALLOWANCE * r_inertia[largest]) {
        r_inertia[largest] = others;
    }
}

// The inertials whose body is the one standing for p_node's children, in the
// order the world adds them to the model. The world doesn't look inside other
// elements, so neither does this.
void find_inertials(const Node *p_node, std::vector<const MujocoInertial *> &r_found)
{
    for (int i = 0; i < p_node->get_child_count(); i++) {
        const Node *child = p_node->get_child(i);
        if (const MujocoInertial *inertial = Object::cast_to<MujocoInertial>(child)) {
            r_found.push_back(inertial);
        } else if (!Object::cast_to<MujocoElement>(child) && !Object::cast_to<MujocoWorld>(child)) {
            find_inertials(child, r_found);
        }
    }
}

} // namespace

void MujocoInertial::_bind_methods()
{
    ClassDB::bind_method(D_METHOD("get_body"), &MujocoInertial::get_body);
    ClassDB::bind_method(D_METHOD("is_in_effect"), &MujocoInertial::is_in_effect);
    ClassDB::bind_method(D_METHOD("get_equivalent_box_half_extents"), &MujocoInertial::get_equivalent_box_half_extents);
}

// Lists the attributes here, so the inspector shows them under "MujocoInertial".
void MujocoInertial::_get_property_list(List<PropertyInfo> *r_list) const
{
    get_attribute_property_list(r_list);
}

const MujocoAttribute *MujocoInertial::get_attribute_table(int &r_count) const
{
    r_count = ATTRIBUTE_COUNT;
    return ATTRIBUTES;
}

// MuJoCo's defaults are zero, which it refuses for a body that moves. These
// make a new inertial valid as it is.
Variant MujocoInertial::get_inherited_value(int p_index) const
{
    switch (p_index) {
        case MASS:
            return 1.0;
        case INERTIA:
            return Vector3(0.01, 0.01, 0.01);
    }
    return Variant();
}

MujocoBody *MujocoInertial::get_body() const
{
    // The nearest body above, as long as only plain nodes are in between. Under
    // the world itself, or under another element, there is none.
    for (Node *node = get_parent(); node; node = node->get_parent()) {
        if (MujocoBody *body = Object::cast_to<MujocoBody>(node)) {
            return body;
        }
        if (Object::cast_to<MujocoElement>(node) || Object::cast_to<MujocoWorld>(node)) {
            return nullptr;
        }
    }
    return nullptr;
}

bool MujocoInertial::is_in_effect() const
{
    const MujocoBody *body = get_body();
    if (!body || !body->get_world()) {
        return false;
    }
    std::vector<const MujocoInertial *> inertials;
    find_inertials(body, inertials);
    return !inertials.empty() && inertials[0] == this;
}

mjsBody *MujocoInertial::add_to_spec(mjSpec *p_spec, mjsBody *p_body, const Transform3D &p_transform) const
{
    // The world body never moves, so it has no inertia to give. A body that
    // already has an inertial keeps its first one.
    if (p_body == mjs_findBody(p_spec, "world") || p_body->explicitinertial) {
        return nullptr;
    }
    p_body->explicitinertial = 1;
    // Mass and inertia are always written: their defaults are ours, not MuJoCo's.
    p_body->mass = get_attribute(MASS);
    to_mujoco_inertia(get_attribute(INERTIA), p_body->inertia);
    // The node's pose in its body is the inertial frame: the centre of mass and
    // the principal axes.
    mujoco_convert::to_mujoco(p_transform, p_body->ipos, p_body->iquat);
    // An inertial can't contain other elements.
    return nullptr;
}

int MujocoInertial::find_mujoco_id(const mjModel *p_model) const
{
    const MujocoBody *body = get_body();
    if (!body || !is_in_effect()) {
        return -1;
    }
    return mj_name2id(p_model, mjOBJ_BODY, body->get_mujoco_name().utf8().get_data());
}

// Mass and inertia are plain numbers in the compiled model, but MuJoCo derives
// other constants from them (the mass of each subtree, among others), so those
// are recomputed afterwards.
bool MujocoInertial::write_live(int p_index, MujocoWorld &p_world) const
{
    mjModel *model = p_world.get_model();
    const int id = get_mujoco_id();
    switch (p_index) {
        case MASS:
            model->body_mass[id] = get_attribute(MASS);
            break;
        case INERTIA:
            to_mujoco_inertia(get_attribute(INERTIA), &model->body_inertia[3 * id]);
            break;
        default:
            return false;
    }
    p_world.refresh_model_constants();
    return true;
}

// A uniform box with half-sides a, b, c and mass m has moments
//   Ix = m (b^2 + c^2) / 3,  Iy = m (a^2 + c^2) / 3,  Iz = m (a^2 + b^2) / 3,
// so a^2 = 3 (Iy + Iz - Ix) / (2 m), and likewise for b and c. Moments that no
// box has (one larger than the other two together) give a side of zero.
Vector3 MujocoInertial::get_equivalent_box_half_extents() const
{
    const double mass = get_attribute(MASS);
    const Vector3 inertia = get_attribute(INERTIA);
    if (mass <= 0) {
        return Vector3();
    }
    const auto side = [mass](double p_other_a, double p_other_b, double p_own) {
        return Math::sqrt(MAX(0.0, 3.0 * (p_other_a + p_other_b - p_own) / (2.0 * mass)));
    };
    return Vector3(side(inertia.y, inertia.z, inertia.x), side(inertia.x, inertia.z, inertia.y), side(inertia.x, inertia.y, inertia.z));
}

PackedStringArray MujocoInertial::_get_configuration_warnings() const
{
    PackedStringArray warnings = MujocoElement::_get_configuration_warnings();
    if (!get_body()) {
        warnings.push_back("A MujocoInertial only has an effect directly under a MujocoBody (plain Node3D nodes in between are fine).");
    } else if (!is_in_effect()) {
        warnings.push_back("This body already has a MujocoInertial above this one, which is the one used. This one has no effect.");
    }
    return warnings;
}

void MujocoInertial::_notification(int p_what)
{
    // Where the node sits decides whether it has an effect.
    if (p_what == NOTIFICATION_PARENTED || p_what == NOTIFICATION_UNPARENTED || p_what == NOTIFICATION_ENTER_TREE) {
        update_configuration_warnings();
    }
}

void MujocoInertial::attributes_changed()
{
    // The editor draws the equivalent box.
    update_gizmos();
}
