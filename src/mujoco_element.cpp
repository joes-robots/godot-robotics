#include "mujoco_element.h"

#include <godot_cpp/variant/utility_functions.hpp>

#include <godot_cpp/classes/engine.hpp>

#include "mujoco_body.h"
#include "mujoco_default.h"
#include "mujoco_world.h"

using namespace godot;

MujocoElement::MujocoElement()
{
    // Ask Godot to send NOTIFICATION_LOCAL_TRANSFORM_CHANGED when this node is
    // moved; it doesn't by default.
    set_notify_local_transform(true);
}

void MujocoElement::_bind_methods()
{
    ClassDB::bind_method(D_METHOD("get_mujoco_name"), &MujocoElement::get_mujoco_name);
    ClassDB::bind_method(D_METHOD("get_mujoco_id"), &MujocoElement::get_mujoco_id);
    ClassDB::bind_method(D_METHOD("set_mujoco_name_override", "name"), &MujocoElement::set_mujoco_name_override);
    ClassDB::bind_method(D_METHOD("get_mujoco_name_override"), &MujocoElement::get_mujoco_name_override);
    ADD_PROPERTY(PropertyInfo(Variant::STRING, "mujoco_name", PROPERTY_HINT_PLACEHOLDER_TEXT, "Node path from the world"), "set_mujoco_name_override", "get_mujoco_name_override");

    ClassDB::bind_method(D_METHOD("has_override", "name"), &MujocoElement::has_override);
    ClassDB::bind_method(D_METHOD("clear_override", "name"), &MujocoElement::clear_override);
    ClassDB::bind_method(D_METHOD("get_overrides"), &MujocoElement::get_overrides);
    ClassDB::bind_method(D_METHOD("set_overrides", "overrides"), &MujocoElement::set_overrides);
    // The one property that is saved. NO_EDITOR means "stored, but not shown in
    // the inspector": the inspector shows the individual attributes instead.
    ADD_PROPERTY(PropertyInfo(Variant::DICTIONARY, "overrides", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NO_EDITOR), "set_overrides", "get_overrides");

    ClassDB::bind_method(D_METHOD("set_default_class", "class"), &MujocoElement::set_default_class);
    ClassDB::bind_method(D_METHOD("get_default_class"), &MujocoElement::get_default_class);
    ClassDB::bind_method(D_METHOD("get_used_class"), &MujocoElement::get_used_class);
    ADD_PROPERTY(PropertyInfo(Variant::STRING, "default_class", PROPERTY_HINT_PLACEHOLDER_TEXT, "The body's child_class, else main"), "set_default_class", "get_default_class");
}

// ---- Default classes ----

void MujocoElement::set_default_class(const String &p_class)
{
    default_class = p_class;
    if (MujocoWorld *world = get_world()) {
        world->default_classes_changed();
    }
}

String MujocoElement::get_default_class() const
{
    return default_class;
}

MujocoDefault *MujocoElement::get_used_class() const
{
    const MujocoWorld *world = get_world();
    if (!world || class_owner || !get_class_section()) {
        return nullptr;
    }
    // The element's own class, else the nearest enclosing body's child class.
    String name = default_class;
    for (const Node *node = get_parent(); name.is_empty() && node && node != world; node = node->get_parent()) {
        if (const MujocoBody *body = Object::cast_to<MujocoBody>(node)) {
            name = body->get_child_class();
        }
    }
    if (!name.is_empty()) {
        if (MujocoDefault *found = world->find_default_class(name)) {
            return found;
        }
        // An unknown class: the configuration warning says so; main is used.
    }
    return world->get_main_class();
}

bool MujocoElement::get_class_value(int p_index, Variant &r_value) const
{
    const char *section = get_class_section();
    if (!section) {
        return false;
    }
    // A class's own section inherits from the class's parent.
    const MujocoDefault *c = class_owner ? class_owner->get_parent_class() : get_used_class();
    for (; c; c = c->get_parent_class()) {
        if (c->get_section(section)->get_override(p_index, r_value)) {
            return true;
        }
    }
    return false;
}

mjsDefault *MujocoElement::get_spec_class(mjSpec *p_spec) const
{
    // Always a class, never nullptr: given none, MuJoCo would take the body's
    // childclass, which an element's own default_class may differ from.
    const MujocoDefault *used = get_used_class();
    mjsDefault *found = used && !used->is_main() ? mjs_findDefault(p_spec, used->get_class_name().utf8().get_data()) : nullptr;
    return found ? found : mjs_getSpecDefault(p_spec); // the root class, which is main
}

void MujocoElement::inherited_value_changed(int p_index)
{
    if (has_override(get_attribute_name(p_index))) {
        return; // this element sets its own value
    }
    apply_attribute_change(p_index);
    attributes_changed();
    notify_property_list_changed();
}

void MujocoElement::classes_changed()
{
    update_configuration_warnings();
    attributes_changed();
    notify_property_list_changed();
}

PackedStringArray MujocoElement::_get_configuration_warnings() const
{
    PackedStringArray warnings = Node3D::_get_configuration_warnings();
    const MujocoWorld *world = get_world();
    if (world && get_class_section() && !default_class.is_empty() && !world->find_default_class(default_class)) {
        warnings.push_back(String("There is no default class \"") + default_class + String("\" in this world; main is used instead."));
    }
    return warnings;
}

void MujocoElement::_validate_property(PropertyInfo &p_property) const
{
    if (p_property.name != StringName("default_class")) {
        return;
    }
    // Bodies have no class; nor do a class's own sections.
    if (!get_class_section() || class_owner) {
        p_property.usage = PROPERTY_USAGE_NONE;
        return;
    }
    // Suggest the world's classes.
    if (const MujocoWorld *world = get_world()) {
        p_property.hint = PROPERTY_HINT_ENUM_SUGGESTION;
        p_property.hint_string = String(",").join(world->get_default_class_names());
    }
}

void MujocoElement::list_attribute_properties(List<PropertyInfo> *r_list) const
{
    get_attribute_property_list(r_list);
}

bool MujocoElement::has_attribute(const StringName &p_name) const
{
    return find_attribute(p_name) >= 0;
}

MujocoWorld *MujocoElement::get_world() const
{
    for (Node *node = get_parent(); node; node = node->get_parent()) {
        if (MujocoWorld *world = Object::cast_to<MujocoWorld>(node)) {
            return world;
        }
    }
    return nullptr;
}

String MujocoElement::get_mujoco_name() const
{
    const MujocoWorld *world = get_world();
    if (!world) {
        return String();
    }
    if (!mujoco_name_override.is_empty()) {
        return mujoco_name_override;
    }
    // get_path_to isn't declared const in godot-cpp, but it doesn't modify the node.
    return String(world->get_path_to(const_cast<MujocoElement *>(this)));
}

void MujocoElement::set_mujoco_name_override(const String &p_name)
{
    mujoco_name_override = p_name;
    request_recompile();
}

String MujocoElement::get_mujoco_name_override() const
{
    return mujoco_name_override;
}

int MujocoElement::get_mujoco_id() const
{
    return mujoco_id;
}

void MujocoElement::set_mujoco_id(int p_id)
{
    mujoco_id = p_id;
}

int MujocoElement::find_mujoco_id(const mjModel *p_model) const
{
    return mj_name2id(p_model, get_mujoco_type(), get_mujoco_name().utf8().get_data());
}

Transform3D MujocoElement::get_spec_transform() const
{
    return get_transform();
}

void MujocoElement::transform_changed_by_user()
{
    request_recompile();
}

void MujocoElement::request_recompile()
{
    if (MujocoWorld *world = get_world()) {
        world->request_recompile();
    }
}

// Everything here changes the model's structure, a name in it, or a pose in it,
// so the world has to rebuild. The request is cheap: the world compiles once
// per frame however many requests it gets.
void MujocoElement::_notification(int p_what)
{
    switch (p_what) {
        case NOTIFICATION_EXIT_TREE:
            // The world is still reachable here, so ask it to recompile, then
            // let go of the id: outside a world this element is in no model.
            request_recompile();
            mujoco_id = -1;
            break;
        case NOTIFICATION_ENTER_TREE:
        case NOTIFICATION_PATH_RENAMED:
        case NOTIFICATION_CHILD_ORDER_CHANGED:
            request_recompile();
            break;
        case NOTIFICATION_LOCAL_TRANSFORM_CHANGED:
            if (!applying_simulation_pose) {
                transform_changed_by_user();
            }
            break;
    }
}

// ---- Attributes ----

// By default an element has no attributes.
const MujocoAttribute *MujocoElement::get_attribute_table(int &r_count) const
{
    r_count = 0;
    return nullptr;
}

Variant MujocoElement::get_inherited_value(int p_index) const
{
    return Variant();
}

int MujocoElement::find_attribute(const StringName &p_name) const
{
    int count = 0;
    const MujocoAttribute *table = get_attribute_table(count);
    const String name = p_name;
    for (int i = 0; i < count; i++) {
        if (name == table[i].name) {
            return i;
        }
    }
    return -1;
}

bool MujocoElement::get_override(int p_index, Variant &r_value) const
{
    int count = 0;
    const MujocoAttribute *table = get_attribute_table(count);
    const String name = table[p_index].name;
    if (!overrides.has(name)) {
        return false;
    }
    r_value = overrides[name];
    return true;
}

Variant MujocoElement::get_attribute(int p_index) const
{
    Variant value;
    if (!get_override(p_index, value) && !get_class_value(p_index, value)) {
        value = get_inherited_value(p_index);
    }
    return value;
}

StringName MujocoElement::get_attribute_name(int p_index) const
{
    int count = 0;
    return get_attribute_table(count)[p_index].name;
}

void MujocoElement::attributes_changed()
{
}

bool MujocoElement::write_live(int p_index, MujocoWorld &p_world) const
{
    return false;
}

void MujocoElement::apply_attribute_change(int p_index)
{
    // A class's own section: the class passes the change on to its elements.
    if (class_owner) {
        class_owner->section_value_changed(this, p_index);
        return;
    }
    // In the editor nothing is simulating, so there is no state to protect:
    // always rebuild, which also keeps the exported model exact.
    MujocoWorld *world = get_world();
    const bool can_be_live = p_index >= 0 && world && world->get_model() && mujoco_id >= 0
            && !Engine::get_singleton()->is_editor_hint();
    if (can_be_live && write_live(p_index, *world)) {
        return;
    }
    request_recompile();
}

void MujocoElement::customize_attribute_property(int p_index, PropertyInfo &r_property) const
{
}

bool MujocoElement::changes_attribute_presentation(int p_index) const
{
    return false;
}

bool MujocoElement::has_override(const StringName &p_name) const
{
    return overrides.has(String(p_name));
}

void MujocoElement::clear_override(const StringName &p_name)
{
    if (overrides.erase(String(p_name))) {
        apply_attribute_change(find_attribute(p_name));
        attributes_changed();
        // Refreshes the inspector's revert arrow.
        notify_property_list_changed();
    }
}

Dictionary MujocoElement::get_overrides() const
{
    return overrides.duplicate();
}

// Replaces all overrides. This is what loading a scene calls. Each entry goes
// through _set, so it gets the same checking as setting the property directly.
void MujocoElement::set_overrides(const Dictionary &p_overrides)
{
    overrides.clear();
    const Array names = p_overrides.keys();
    for (int i = 0; i < names.size(); i++) {
        const StringName name = names[i];
        if (find_attribute(name) < 0) {
            WARN_PRINT(String("Ignoring unknown attribute '") + String(name) + String("' on ") + get_class() + String("."));
            continue;
        }
        _set(name, p_overrides[names[i]]);
    }
    request_recompile();
    attributes_changed();
}

// Shows each attribute in the inspector. PROPERTY_USAGE_EDITOR means "shown, but
// not saved": the values are saved through `overrides` instead.
void MujocoElement::get_attribute_property_list(List<PropertyInfo> *r_list) const
{
    int count = 0;
    const MujocoAttribute *table = get_attribute_table(count);
    for (int i = 0; i < count; i++) {
        PropertyInfo property(table[i].type, table[i].name, table[i].hint, table[i].hint_string, PROPERTY_USAGE_EDITOR);
        customize_attribute_property(i, property);
        r_list->push_back(property);
    }
}

// Reading an attribute gives its override if it has one, else what it inherits.
bool MujocoElement::_get(const StringName &p_name, Variant &r_value) const
{
    const int index = find_attribute(p_name);
    if (index < 0) {
        return false;
    }
    r_value = get_attribute(index);
    return true;
}

// Writing an attribute stores an override. Writing null removes it.
bool MujocoElement::_set(const StringName &p_name, const Variant &p_value)
{
    const int index = find_attribute(p_name);
    if (index < 0) {
        return false;
    }
    const String name = p_name;

    if (p_value.get_type() == Variant::NIL) {
        clear_override(p_name);
        return true;
    }

    // Store the value as the attribute's own type, e.g. an int given for a
    // float attribute becomes a float.
    int count = 0;
    const Variant::Type type = get_attribute_table(count)[index].type;
    ERR_FAIL_COND_V_MSG(!Variant::can_convert_strict(p_value.get_type(), type), true,
            name + String(" must be of type ") + Variant::get_type_name(type) + String("."));

    const bool was_overridden = overrides.has(name);
    overrides[name] = UtilityFunctions::type_convert(p_value, type);
    apply_attribute_change(index);
    attributes_changed();
    // Rebuild the inspector only when what it shows has changed shape: the
    // revert arrow has just become available, or other attributes are now
    // presented differently. (Doing it on every change would interrupt
    // dragging a value.)
    if (!was_overridden || changes_attribute_presentation(index)) {
        notify_property_list_changed();
    }
    return true;
}

// An attribute can be reverted when it is overridden. Reverting assigns the
// value given here, null, which _set treats as "remove the override".
bool MujocoElement::_property_can_revert(const StringName &p_name) const
{
    return find_attribute(p_name) >= 0 && has_override(p_name);
}

bool MujocoElement::_property_get_revert(const StringName &p_name, Variant &r_value) const
{
    if (find_attribute(p_name) < 0) {
        return false;
    }
    r_value = Variant();
    return true;
}
