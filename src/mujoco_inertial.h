#pragma once

#include "mujoco_element.h"

class MujocoBody;

// A body's mass and inertia, given explicitly (<inertial> in MJCF).
//
// Without one, MuJoCo works a body's mass and inertia out from its geoms. With
// one, these values are used instead and the body's geoms add no mass. Most
// robot models describe their links this way, with values from CAD.
//
// It goes under the MujocoBody it describes. Its position is the body's center
// of mass and its rotation the body's principal axes of inertia. A body takes
// its first MujocoInertial; one anywhere else (directly under the world, under
// a geom, or a second one in a body) has no effect, and the editor says so.
//
// Attributes (see MujocoElement for how they are stored):
//
//   mass      kg.
//   inertia   the principal moments of inertia, kg m^2, about the node's own
//             x, y and z axes (as RigidBody3D's `inertia`). MuJoCo requires
//             them positive, and each no larger than the sum of the other two.
//             Moments exactly on that limit (a flat plate's) can land a hair
//             past it after rounding to single precision; if so, the largest
//             is lowered back to the limit when compiling.
//
// Like a geom's size, these always have a value: 1 kg and 0.01 kg m^2 (a solid
// ball about 30 cm across), so a new inertial is valid as it is.
//
// Changing mass or inertia while the game runs takes effect at once, without
// rebuilding the model. Moving the node rebuilds it, like any other move.
//
// Its id (get_mujoco_id) is its body's: the index of the body in the model.
class MujocoInertial : public MujocoElement {
    GDCLASS(MujocoInertial, MujocoElement);

public:
    mjsBody *add_to_spec(mjSpec *p_spec, mjsBody *p_body, const godot::Transform3D &p_transform) const override;
    mjtObj get_mujoco_type() const override { return mjOBJ_BODY; }
    int find_mujoco_id(const mjModel *p_model) const override;

    // The body this inertial describes, or nullptr if it doesn't describe one.
    MujocoBody *get_body() const;
    // True if this is the inertial its body uses: the first one in it.
    bool is_in_effect() const;

    // Half the sides of the uniform box that has this mass and inertia, along
    // the node's own axes. What the editor draws.
    godot::Vector3 get_equivalent_box_half_extents() const;

    godot::PackedStringArray _get_configuration_warnings() const override;

protected:
    static void _bind_methods();
    void _notification(int p_what);
    void _get_property_list(godot::List<godot::PropertyInfo> *r_list) const;

    const MujocoAttribute *get_attribute_table(int &r_count) const override;
    godot::Variant get_inherited_value(int p_index) const override;
    bool write_live(int p_index, MujocoWorld &p_world) const override;
    void attributes_changed() override;
};
