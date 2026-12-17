#include "mujoco_default.h"

#include <godot_cpp/variant/callable_method_pointer.hpp>

#include "mujoco_geom.h"
#include "mujoco_joint.h"
#include "mujoco_world.h"

using namespace godot;

MujocoDefault::MujocoDefault()
{
    sections[0] = memnew(MujocoGeom);
    sections[1] = memnew(MujocoJoint);
    for (MujocoElement *section : sections) {
        section->class_owner = this;
        // What a section shows can depend on its values; so does the class's.
        section->connect("property_list_changed", callable_mp(static_cast<Object *>(this), &Object::notify_property_list_changed));
    }
}

MujocoDefault::~MujocoDefault()
{
    for (MujocoElement *&section : sections) {
        memdelete(section);
        section = nullptr;
    }
}

MujocoWorld *MujocoDefault::get_world() const
{
    for (Node *node = get_parent(); node; node = node->get_parent()) {
        if (MujocoWorld *world = Object::cast_to<MujocoWorld>(node)) {
            return world;
        }
    }
    return nullptr;
}

String MujocoDefault::get_class_name() const
{
    return class_name_override.is_empty() ? String(get_name()) : class_name_override;
}

void MujocoDefault::set_class_name_override(const String &p_name)
{
    class_name_override = p_name;
    if (MujocoWorld *world = get_world()) {
        world->default_classes_changed();
    }
}

String MujocoDefault::get_class_name_override() const
{
    return class_name_override;
}

bool MujocoDefault::is_main() const
{
    return get_class_name() == String("main") && Object::cast_to<MujocoWorld>(get_parent());
}

bool MujocoDefault::is_placed_correctly() const
{
    return Object::cast_to<MujocoWorld>(get_parent()) || Object::cast_to<MujocoDefault>(get_parent());
}

MujocoDefault *MujocoDefault::get_parent_class() const
{
    if (MujocoDefault *parent = Object::cast_to<MujocoDefault>(get_parent())) {
        return parent;
    }
    if (is_main()) {
        return nullptr;
    }
    // Top-level classes inherit from main, if there is one.
    MujocoWorld *world = get_world();
    MujocoDefault *main_class = world ? world->get_main_class() : nullptr;
    return main_class != this ? main_class : nullptr;
}

bool MujocoDefault::inherits_from(const MujocoDefault *p_class) const
{
    for (const MujocoDefault *c = this; c; c = c->get_parent_class()) {
        if (c == p_class) {
            return true;
        }
    }
    return false;
}

MujocoElement *MujocoDefault::get_section(const String &p_section) const
{
    for (MujocoElement *section : sections) {
        if (p_section == section->get_class_section()) {
            return section;
        }
    }
    return nullptr;
}

void MujocoDefault::write_to_spec(mjsDefault *p_default) const
{
    for (const MujocoElement *section : sections) {
        section->write_class_values(p_default);
    }
}

void MujocoDefault::import_from_spec(const mjsDefault *p_class, const mjsDefault *p_parent, bool p_degrees)
{
    for (MujocoElement *section : sections) {
        section->import_class_values(p_class, p_parent, p_degrees);
    }
}

void MujocoDefault::section_value_changed(const MujocoElement *p_section, int p_index)
{
    if (MujocoWorld *world = get_world()) {
        world->class_value_changed(this, p_section->get_class_section(), p_index);
    }
}

// ---- Properties: "geom/density" and the like ----

MujocoElement *MujocoDefault::split_property(const StringName &p_name, StringName &r_attribute) const
{
    const String name = p_name;
    const int slash = name.find("/");
    if (slash < 0) {
        return nullptr;
    }
    MujocoElement *section = get_section(name.substr(0, slash));
    if (!section) {
        return nullptr;
    }
    r_attribute = name.substr(slash + 1);
    return section->has_attribute(r_attribute) ? section : nullptr;
}

bool MujocoDefault::_set(const StringName &p_name, const Variant &p_value)
{
    StringName attribute;
    MujocoElement *section = split_property(p_name, attribute);
    if (!section) {
        return false;
    }
    section->set(attribute, p_value);
    return true;
}

bool MujocoDefault::_get(const StringName &p_name, Variant &r_value) const
{
    StringName attribute;
    const MujocoElement *section = split_property(p_name, attribute);
    if (!section) {
        return false;
    }
    r_value = section->get(attribute);
    return true;
}

// Each section's attributes, under a heading of its own. Editor-only: the
// values are saved through `overrides`.
void MujocoDefault::_get_property_list(List<PropertyInfo> *r_list) const
{
    for (const MujocoElement *section : sections) {
        const String name = section->get_class_section();
        r_list->push_back(PropertyInfo(Variant::NIL, name.capitalize(), PROPERTY_HINT_NONE, name + String("/"), PROPERTY_USAGE_GROUP));
        List<PropertyInfo> attributes;
        section->list_attribute_properties(&attributes);
        for (const PropertyInfo &attribute : attributes) {
            PropertyInfo property = attribute;
            property.name = name + String("/") + String(attribute.name);
            r_list->push_back(property);
        }
    }
}

bool MujocoDefault::_property_can_revert(const StringName &p_name) const
{
    StringName attribute;
    const MujocoElement *section = split_property(p_name, attribute);
    return section && section->has_override(attribute);
}

bool MujocoDefault::_property_get_revert(const StringName &p_name, Variant &r_value) const
{
    StringName attribute;
    if (!split_property(p_name, attribute)) {
        return false;
    }
    r_value = Variant(); // null removes the value, as on an element
    return true;
}

void MujocoDefault::set_overrides(const Dictionary &p_overrides)
{
    for (MujocoElement *section : sections) {
        section->set_overrides(p_overrides.get(String(section->get_class_section()), Dictionary()));
    }
}

Dictionary MujocoDefault::get_overrides() const
{
    Dictionary result;
    for (const MujocoElement *section : sections) {
        const Dictionary overrides = section->get_overrides();
        if (!overrides.is_empty()) {
            result[String(section->get_class_section())] = overrides;
        }
    }
    return result;
}

PackedStringArray MujocoDefault::_get_configuration_warnings() const
{
    PackedStringArray warnings = Node::_get_configuration_warnings();
    const MujocoWorld *world = get_world();
    if (!world) {
        warnings.push_back("A MujocoDefault only has an effect under a MujocoWorld.");
        return warnings;
    }
    if (!is_placed_correctly()) {
        warnings.push_back("A MujocoDefault must be directly under the MujocoWorld or under another MujocoDefault.");
    } else if (get_class_name() == String("main") && !is_main()) {
        warnings.push_back("Only a class directly under the MujocoWorld can be \"main\": MuJoCo has one root class.");
    }
    if (world->find_default_class(get_class_name()) != this) {
        warnings.push_back(String("Another class in this world is also called \"") + get_class_name() + String("\"; class names must be unique."));
    }
    return warnings;
}

void MujocoDefault::_notification(int p_what)
{
    switch (p_what) {
        case NOTIFICATION_ENTER_TREE:
        case NOTIFICATION_EXIT_TREE:
        case NOTIFICATION_PATH_RENAMED:
        case NOTIFICATION_CHILD_ORDER_CHANGED:
            // The world is still reachable on exit.
            if (MujocoWorld *world = get_world()) {
                world->default_classes_changed();
            }
            update_configuration_warnings();
            break;
    }
}

void MujocoDefault::_bind_methods()
{
    ClassDB::bind_method(D_METHOD("get_class_name"), &MujocoDefault::get_class_name);
    ClassDB::bind_method(D_METHOD("set_class_name_override", "name"), &MujocoDefault::set_class_name_override);
    ClassDB::bind_method(D_METHOD("get_class_name_override"), &MujocoDefault::get_class_name_override);
    ClassDB::bind_method(D_METHOD("is_main"), &MujocoDefault::is_main);
    ClassDB::bind_method(D_METHOD("get_parent_class"), &MujocoDefault::get_parent_class);
    ClassDB::bind_method(D_METHOD("set_overrides", "overrides"), &MujocoDefault::set_overrides);
    ClassDB::bind_method(D_METHOD("get_overrides"), &MujocoDefault::get_overrides);
    ADD_PROPERTY(PropertyInfo(Variant::STRING, "class_name", PROPERTY_HINT_PLACEHOLDER_TEXT, "Node name"), "set_class_name_override", "get_class_name_override");
    ADD_PROPERTY(PropertyInfo(Variant::DICTIONARY, "overrides", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NO_EDITOR), "set_overrides", "get_overrides");
}
