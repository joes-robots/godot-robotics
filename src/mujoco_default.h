#pragma once

#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <mujoco/mujoco.h>

class MujocoElement;
class MujocoWorld;

// A MuJoCo default class (<default class="..."> in MJCF): attribute values that
// geoms and joints take when they don't set them themselves.
//
// Classes are MujocoDefault nodes directly under a MujocoWorld, or nested in
// one another: a nested class inherits from the class it is in. A top-level
// class named "main" is MuJoCo's root class: every other top-level class
// inherits from it, and elements that name no class use it. Below all classes
// are MuJoCo's built-in defaults (and, for a geom's size, ours; see MujocoGeom).
//
// Which class an element uses: the class named by its `default_class`, else the
// `child_class` of its nearest MujocoBody ancestor that has one, else "main".
//
// The class's name is its node name, or `class_name` if set. Class names in
// MJCF files often contain "/", which node names can't; the importer sets
// `class_name` then.
//
// The inspector shows a Geom and a Joint section with the attributes of those
// elements: each is inherited from the parent class or set here, and reverting
// removes it, as on an element. Scripts name them with the section in front:
// default_class.set("geom/density", 500).
//
// Changing a value while the game runs is passed on to the elements that
// inherit it, live where the attribute is (joint damping, geom friction...),
// otherwise by rebuilding the model.
//
// Classes are also written into the compiled spec as MuJoCo classes, and
// elements are created from them, so to_mjcf() writes the <default> tree.
class MujocoDefault : public godot::Node {
    GDCLASS(MujocoDefault, godot::Node);

public:
    MujocoDefault();
    ~MujocoDefault();

    // The nearest MujocoWorld above, or nullptr.
    MujocoWorld *get_world() const;
    // The name elements refer to it by: class_name if set, else the node name.
    godot::String get_class_name() const;
    void set_class_name_override(const godot::String &p_name);
    godot::String get_class_name_override() const;
    // MuJoCo's root class: directly under the world and called "main".
    bool is_main() const;
    // The class this one inherits from, or nullptr for MuJoCo's built-ins.
    MujocoDefault *get_parent_class() const;
    // True if this class is p_class or inherits from it.
    bool inherits_from(const MujocoDefault *p_class) const;
    // True where a class can be: directly under a world or in another class.
    bool is_placed_correctly() const;

    // The element holding this class's values for one section ("geom" or
    // "joint"), or nullptr. Its overrides are this class's own values.
    MujocoElement *get_section(const godot::String &p_section) const;
    // Writes this class's own values into a MuJoCo class.
    void write_to_spec(mjsDefault *p_default) const;
    // For the importer: takes as this class's own values what MuJoCo class
    // p_class changes from p_parent (nullptr: from MuJoCo's built-ins).
    void import_from_spec(const mjsDefault *p_class, const mjsDefault *p_parent, bool p_degrees);

    // All sections' own values, {section: {attribute: value}}. Scenes save this.
    void set_overrides(const godot::Dictionary &p_overrides);
    godot::Dictionary get_overrides() const;

    // Called by a section element when one of its values changed.
    void section_value_changed(const MujocoElement *p_section, int p_index);

    godot::PackedStringArray _get_configuration_warnings() const override;

protected:
    static void _bind_methods();
    void _notification(int p_what);
    bool _set(const godot::StringName &p_name, const godot::Variant &p_value);
    bool _get(const godot::StringName &p_name, godot::Variant &r_value) const;
    void _get_property_list(godot::List<godot::PropertyInfo> *r_list) const;
    bool _property_can_revert(const godot::StringName &p_name) const;
    bool _property_get_revert(const godot::StringName &p_name, godot::Variant &r_value) const;

private:
    // Splits "geom/density" into the geom section and "density". nullptr if
    // p_name isn't one of this class's properties.
    MujocoElement *split_property(const godot::StringName &p_name, godot::StringName &r_attribute) const;

    static constexpr int SECTION_COUNT = 2;
    // A MujocoGeom and a MujocoJoint holding this class's values. Not in the
    // scene tree; owned by this node.
    MujocoElement *sections[SECTION_COUNT] = {};
    // `class_name`; empty means "use the node name".
    godot::String class_name_override;
};
