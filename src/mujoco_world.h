#pragma once

#include <map>

#include <memory>
#include <vector>

#include "godot_cpp/classes/node3d.hpp"
#include "godot_cpp/variant/utility_functions.hpp"
#include <mujoco/mujoco.h>

struct MjSpecDeleter {
    void operator()(mjSpec* s) const { if (s) mj_deleteSpec(s); }
};
struct MjModelDeleter {
    void operator()(mjModel* m) const { if (m) mj_deleteModel(m); }
};
struct MjDataDeleter {
    void operator()(mjData* d) const { if (d) mj_deleteData(d); }
};

class MujocoWorld : public godot::Node3D {
    GDCLASS(MujocoWorld, godot::Node3D);

public:
    MujocoWorld();

    // Compiling
    bool compile();
    void request_recompile();
    bool is_compiled() const;
    godot::String get_compile_error() const;
    godot::String to_mjcf() const;

    // The compiled model and its simulation state, for element classes to read
    // and write. Both are nullptr until a compile has succeeded, and both are
    // replaced by every later successful compile, so don't hold on to them.
    mjModel *get_model() const { return model.get(); }
    mjData *get_data() const { return data.get(); }
    // To be called after writing positions or velocities into the data
    // directly: recomputes what follows from them and moves the body nodes.
    void state_changed();

    // To be called after changing a model parameter that MuJoCo derives other
    // constants from (inertia, in practice). Recomputes them, keeping the
    // simulation's state.
    void refresh_model_constants();

    // The whole state as arrays, in MuJoCo's own layout and coordinate
    // convention (not converted to Godot's): positions of every joint, and
    // velocities of every degree of freedom. See MujocoJoint for where a
    // joint's entries are.
    godot::PackedFloat64Array get_qpos() const;
    void set_qpos(const godot::PackedFloat64Array &p_qpos);
    godot::PackedFloat64Array get_qvel() const;
    void set_qvel(const godot::PackedFloat64Array &p_qvel);

    // Default classes (see MujocoDefault). The class called p_name, or nullptr.
    class MujocoDefault *find_default_class(const godot::String &p_name) const;
    // The root class: a class directly under this world called "main", or nullptr.
    class MujocoDefault *get_main_class() const;
    godot::PackedStringArray get_default_class_names() const;
    // To be called when classes are added, removed, renamed or moved, or an
    // element's or body's choice of class changes.
    void default_classes_changed();
    // To be called by a class when its value for one attribute of a section
    // changed: passes it on to the elements that inherit it.
    void class_value_changed(const class MujocoDefault *p_class, const godot::String &p_section, int p_index);

    // Simulating
    void step(int p_steps = 1);
    void reset();
    double get_time() const;
    bool has_simulation_error() const;
    void set_paused(bool p_paused);
    bool is_paused() const;
    void _physics_process(double p_delta) override;

    // Signal handlers
    void on_ready();
    void on_entered_tree();
    void on_exited_tree();
    void on_renamed();
    void on_child_order_changed();
    void on_disabled();
    void on_enabled();

protected:
    // Godot built-ins
    static void _bind_methods();
    void _notification(int p_what);

    // Options are dynamic properties, described by the table in mujoco_options.cpp.
    void _get_property_list(godot::List<godot::PropertyInfo> *r_list) const;
    bool _get(const godot::StringName &p_name, godot::Variant &r_value) const;
    bool _set(const godot::StringName &p_name, const godot::Variant &p_value);
    bool _property_can_revert(const godot::StringName &p_name) const;
    bool _property_get_revert(const godot::StringName &p_name, godot::Variant &r_value) const;

    // Mujoco-specific
    void add_children_to_spec(godot::Node *p_node, mjSpec *p_spec, mjsBody *p_body, const godot::Transform3D &p_transform) const;
    void add_classes_to_spec(mjSpec *p_spec) const;
    void add_class_to_spec(class MujocoDefault *p_class, mjSpec *p_spec, mjsDefault *p_parent) const;
    // Calls p_function on every element below p_node (not in nested worlds).
    template <typename F>
    void for_each_element(godot::Node *p_node, const F &p_function);
    void handle_failure(const mjSpec *p_spec);
    void compile_if_pending();
    void assign_ids(godot::Node *p_node);
    bool advance(int p_steps);
    void sync_poses();

private:
    // True once _ready has made the first compile attempt.
    bool initialized = false;
    // True while a deferred compile is queued for the end of this frame.
    bool recompile_pending = false;
    // Why the last compile failed; empty if it succeeded.
    godot::String compile_error;

    // The result of the last successful compile: the spec the model was built
    // from, the model, and its simulation state. All three are replaced together.
    std::unique_ptr<mjSpec, MjSpecDeleter> spec;
    std::unique_ptr<mjModel, MjModelDeleter> model;
    std::unique_ptr<mjData, MjDataDeleter> data;

    // Every MujocoBody node in the current model, parents before children, for
    // moving them after each step. Held by instance id, not by pointer, so a
    // node that has been freed is noticed instead of used.
    std::vector<uint64_t> body_nodes;

    // Automatic stepping in _physics_process is off while this is true.
    bool paused = false;
    // Frame time not yet simulated, carried to the next physics frame.
    double time_accumulator = 0.0;
    // True after MuJoCo reported an error while stepping. Stepping stays off
    // until reset() or a successful compile.
    bool simulation_error = false;

    // Class name -> class node, rebuilt when classes change (classes_dirty).
    // Held by instance id, so a freed class is noticed.
    mutable std::map<godot::String, uint64_t> class_cache;
    mutable bool classes_dirty = true;
    void rebuild_class_cache() const;

    // The option values, in MuJoCo's own struct and conventions. This is where
    // they live: compile() copies them into the spec, and a change is also
    // written to the compiled model straight away.
    mjOption options;
};
