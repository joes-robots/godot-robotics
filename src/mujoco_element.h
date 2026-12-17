#pragma once

#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <mujoco/mujoco.h>

#include "mujoco_attributes.h"

class MujocoDefault;
class MujocoWorld;

// Base class for every node that becomes part of the MuJoCo model: bodies,
// geoms, and later joints, sites and so on.
//
// It holds what all of them share:
//   - finding the MujocoWorld they belong to,
//   - their name in MuJoCo,
//   - telling the world to recompile when something about them changes,
//   - the add_to_spec() hook the world calls to build the model.
//
//   - storage for attributes (see "Attributes" below).
//
// It is abstract: it can't be created on its own, only through a subclass.
//
// Attributes
// ----------
// An element's MuJoCo attributes (a geom's size, density, ...) are not stored as
// one member variable each. The element stores only the attributes that were
// explicitly set on it, in the `overrides` dictionary, the way an MJCF file only
// lists the attributes written on an element. An attribute that isn't in
// `overrides` is inherited: from the element's default class (a MujocoDefault)
// and the classes that class inherits from, else from MuJoCo's built-in
// defaults.
//
//   geom.density = 500     -> overrides = { "density": 500.0 }
//   geom.density           -> 500 (the override)
//   geom.friction          -> (1, 0.005, 0.0001) (inherited; not in overrides)
//   geom.density = null    -> removes the override; density is inherited again
//
// "Set to the same value as the default" and "not set" are different things
// here, which is what default classes need. Only `overrides` is saved to scenes.
//
// A subclass describes its attributes with a table (get_attribute_table) and
// says what each one's inherited value is (get_inherited_value). This class
// turns that into inspector properties.
class MujocoElement : public godot::Node3D {
    GDCLASS(MujocoElement, godot::Node3D);

public:
    MujocoElement();

    // The nearest MujocoWorld above this node, or nullptr if there is none.
    MujocoWorld *get_world() const;

    // This element's name in the MuJoCo model. Normally its node path relative
    // to the world, e.g. "Arm/Forearm", which is unique because node paths are.
    // Empty if the node is not under a world.
    //
    // The `mujoco_name` property replaces that with a name of your choosing.
    // The importer sets it so that an imported model keeps the exact names from
    // its file. Names must be unique among elements of the same kind; MuJoCo
    // refuses to compile a model in which they aren't.
    godot::String get_mujoco_name() const;
    void set_mujoco_name_override(const godot::String &p_name);
    godot::String get_mujoco_name_override() const;

    // Adds this element to p_spec. Called by the world on every compile.
    //
    //   p_body       the MuJoCo body this element belongs to (its nearest
    //                MujocoBody ancestor, or the world body).
    //   p_transform  this node's pose relative to p_body, in Godot's
    //                convention, with any plain Node3D nodes in between
    //                already folded in.
    //
    // Returns the body that this node's own children belong to. A body returns
    // the body it just created. Elements that can't contain other elements
    // return nullptr, and the world doesn't look at their children.
    virtual mjsBody *add_to_spec(mjSpec *p_spec, mjsBody *p_body, const godot::Transform3D &p_transform) const = 0;

    // Which kind of MuJoCo object this element becomes (body, geom, joint...).
    virtual mjtObj get_mujoco_type() const = 0;

    // This element's id in the compiled model: its index in the model's arrays
    // for its kind of object. -1 while it isn't part of a compiled model. The
    // world sets it after every successful compile; ids can change from one
    // compile to the next.
    int get_mujoco_id() const;
    void set_mujoco_id(int p_id);
    // Looks this element's id up in a newly compiled model; the world calls it
    // after every compile. By default, by name among objects of its type.
    virtual int find_mujoco_id(const mjModel *p_model) const;

    // The transform the world should use for this node when building the model.
    // Normally the node's own transform; see MujocoBody for the exception.
    virtual godot::Transform3D get_spec_transform() const;

    // Attributes. See the class comment.
    bool has_attribute(const godot::StringName &p_name) const;
    bool has_override(const godot::StringName &p_name) const;
    void clear_override(const godot::StringName &p_name);
    godot::Dictionary get_overrides() const;
    void set_overrides(const godot::Dictionary &p_overrides);
    // The attributes as inspector properties, as this element lists them.
    void list_attribute_properties(godot::List<godot::PropertyInfo> *r_list) const;

    // Default classes. Which section of a class holds this kind of element's
    // values ("geom", "joint"), or nullptr if classes don't apply to it.
    virtual const char *get_class_section() const { return nullptr; }
    // The class named by `default_class`; empty means "the enclosing bodies'
    // child_class, else main".
    void set_default_class(const godot::String &p_class);
    godot::String get_default_class() const;
    // The class this element takes its inherited values from, or nullptr.
    MujocoDefault *get_used_class() const;
    // Writes this element's own (overridden) values into the matching section
    // of a MuJoCo class. For the elements a MujocoDefault keeps.
    virtual void write_class_values(mjsDefault *p_default) const {}
    // The reverse, for the importer: sets this section's own values to what
    // MuJoCo class p_class changes from p_parent (nullptr: from MuJoCo's
    // built-ins). p_degrees: the file gives angles in degrees.
    virtual void import_class_values(const mjsDefault *p_class, const mjsDefault *p_parent, bool p_degrees) {}
    // True for the elements a MujocoDefault keeps for its sections.
    bool is_class_section() const { return class_owner != nullptr; }
    // Called by the world when a class's value for attribute p_index changed;
    // if this element inherits it, it takes effect as a change of its own.
    void inherited_value_changed(int p_index);
    // Called by the world when classes were added, removed, renamed or
    // reassigned: what this element inherits may have changed.
    void classes_changed();

    godot::PackedStringArray _get_configuration_warnings() const override;

protected:
    static void _bind_methods();
    void _notification(int p_what);
    void _validate_property(godot::PropertyInfo &p_property) const;

    // The MuJoCo class to create this element from in p_spec: its used class's,
    // else the spec's root class (main, or MuJoCo's built-ins without one).
    mjsDefault *get_spec_class(mjSpec *p_spec) const;

    // Asks the world to recompile. Subclasses call this from property setters.
    void request_recompile();

    // Called when this node is moved by anything other than the simulation.
    // By default that is an edit to the model, so it asks for a recompile.
    virtual void transform_changed_by_user();

    // True while the simulation, not the user, is moving this node. A move made
    // then is a result of the model, not an edit to it, so it must not recompile.
    bool applying_simulation_pose = false;

    // The subclass's attribute table: a static array and its length. Attributes
    // are referred to by their index in this table.
    virtual const MujocoAttribute *get_attribute_table(int &r_count) const;
    // The value attribute p_index has when it isn't overridden.
    virtual godot::Variant get_inherited_value(int p_index) const;

    // The index of the attribute called p_name, or -1.
    int find_attribute(const godot::StringName &p_name) const;
    // Fetches attribute p_index's override. Returns false if it has none.
    bool get_override(int p_index, godot::Variant &r_value) const;
    // Attribute p_index's value in effect: its override, or else what it
    // inherits (from its classes, else the built-in defaults).
    godot::Variant get_attribute(int p_index) const;
    godot::StringName get_attribute_name(int p_index) const;
    // "Live" attributes. Most attribute changes mean rebuilding the model, which
    // restarts the simulation. Some attributes are plain numbers in the compiled
    // model that can simply be overwritten while it runs. For those, a subclass
    // writes the attribute's value in effect into p_world's model here and
    // returns true; returning false means "this one needs a recompile".
    // Only called in a running game, for an element that is in the model.
    virtual bool write_live(int p_index, MujocoWorld &p_world) const;

    // Lets a subclass adjust how attribute p_index is presented in the
    // inspector, depending on the element's current state: for example greying
    // out (PROPERTY_USAGE_READ_ONLY) an attribute that doesn't apply to the
    // current type. If the outcome depends on another attribute, that attribute
    // must report true from changes_attribute_presentation.
    virtual void customize_attribute_property(int p_index, godot::PropertyInfo &r_property) const;
    // True if changing attribute p_index changes how other attributes are presented.
    virtual bool changes_attribute_presentation(int p_index) const;
    // Called after any attribute's value in effect may have changed. For
    // subclasses that keep something in step with their attributes.
    virtual void attributes_changed();

    // Appends this element's attributes as inspector properties. A subclass
    // with attributes calls this from its own _get_property_list. It is not
    // done here in the base class because the inspector files each property
    // under the class whose _get_property_list listed it, and attributes belong
    // under "MujocoGeom" or "MujocoJoint", not "MujocoElement".
    void get_attribute_property_list(godot::List<godot::PropertyInfo> *r_list) const;

    // Godot's dynamic property callbacks, which read and write the attributes.
    bool _get(const godot::StringName &p_name, godot::Variant &r_value) const;
    bool _set(const godot::StringName &p_name, const godot::Variant &p_value);
    bool _property_can_revert(const godot::StringName &p_name) const;
    bool _property_get_revert(const godot::StringName &p_name, godot::Variant &r_value) const;

private:
    friend class MujocoDefault;
    // Set on the elements a MujocoDefault keeps for its sections. They inherit
    // from that class's parent, and report changes to the class.
    MujocoDefault *class_owner = nullptr;
    // `default_class`.
    godot::String default_class;
    // Finds attribute p_index's value in the classes this element inherits from.
    bool get_class_value(int p_index, godot::Variant &r_value) const;

    int mujoco_id = -1;
    // The `mujoco_name` property; empty means "use the node path".
    godot::String mujoco_name_override;

    // Makes a changed attribute take effect: live if possible, else by recompiling.
    void apply_attribute_change(int p_index);

    // Attribute name -> value, for the attributes explicitly set on this element.
    godot::Dictionary overrides;
};
