#include "register_types.h"

#include <atomic>

#include <gdextension_interface.h>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/defs.hpp>
#include <godot_cpp/godot.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <mujoco/mujoco.h>

#include <godot_cpp/classes/editor_plugin_registration.hpp>

// Engine classes registered by hand; see register_engine_class_bindings().
#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/base_material3d.hpp>
#include <godot_cpp/classes/canvas_item.hpp>
#include <godot_cpp/classes/control.hpp>
#include <godot_cpp/classes/editor_file_system.hpp>
#include <godot_cpp/classes/editor_node3d_gizmo.hpp>
#include <godot_cpp/classes/material.hpp>
#include <godot_cpp/classes/mesh.hpp>
#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/classes/node3d_gizmo.hpp>
#include <godot_cpp/classes/object.hpp>
#include <godot_cpp/classes/packed_scene.hpp>
#include <godot_cpp/classes/primitive_mesh.hpp>
#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/classes/resource.hpp>
#include <godot_cpp/classes/standard_material3d.hpp>
#include <godot_cpp/classes/triangle_mesh.hpp>
#include <godot_cpp/classes/viewport.hpp>
#include <godot_cpp/classes/window.hpp>

#include "mujoco_body.h"
#include "mujoco_default.h"
#include "mujoco_editor_plugin.h"
#include "mujoco_element.h"
#include "mujoco_geom.h"
#include "mujoco_importer.h"
#include "mujoco_inertial.h"
#include "mujoco_joint.h"
#include "mujoco_world.h"

using namespace godot;

static mjfLogHandler prev_mujoco_log_handler = nullptr;

// Set by the log handler when MuJoCo reports an error. Atomic because MuJoCo
// may call the handler from its own worker threads.
static std::atomic<bool> mujoco_engine_error{ false };

bool mujoco_take_engine_error() {
	return mujoco_engine_error.exchange(false);
}

// Mujoco exits on error - catch and print these as Godot's errors.
// At this point the Mujoco model/data are no longer valid.
static void mujoco_log_handler(const mjLogMessage* p_msg) {
	String mujoco_msg = "MuJoCo: ";

	mujoco_msg += String::utf8(p_msg->subject) + "\n";
	if (p_msg->body) {
		mujoco_msg += "    " + String::utf8(p_msg->body) + "\n";
	}

	const char* func = p_msg->func ? p_msg->func : "no function";
	const char* file = p_msg->file ? p_msg->file : "no file";

	switch(p_msg->level) {
		case mjLOG_ERROR:
			mujoco_engine_error = true;
			_err_print_error(func, file, p_msg->line, mujoco_msg, true, false);
			break;
		case mjLOG_WARNING:
			_err_print_error(func, file, p_msg->line, mujoco_msg, false, true);
			break;
		default:
			UtilityFunctions::print_verbose(mujoco_msg);
			break;
	}
}

// Working around a godot-cpp 10 problem with MSVC.
//
// When the engine hands C++ an object it created (a node, a mesh loaded from
// disk, the editor's main panel), godot-cpp wraps it in the C++ class for its
// type. It finds how to do that in a table keyed by class name, falling back to
// the nearest parent class in the table. Each engine class header is meant to
// add its class to the table as the extension loads, through an inline static
// member. GCC runs those for every header included; MSVC skips most of them,
// leaving out even Object, Resource and Mesh. Wrapping then fails ("Cannot find
// instance binding callbacks for class ..."), and the object arrives as null.
//
// So the classes the extension receives from the engine, and the base classes
// that everything else falls back to, are added here explicitly. Adding a class
// that is already in the table changes nothing, so this is harmless where the
// automatic registration works.
template <typename T>
static void register_engine_class_binding()
{
	godot::internal::register_engine_class(T::get_class_static(), &T::_gde_binding_callbacks);
}

static void register_engine_class_bindings()
{
	// The base classes every engine object falls back to.
	register_engine_class_binding<Object>();
	register_engine_class_binding<RefCounted>();
	register_engine_class_binding<Resource>();
	register_engine_class_binding<Node>();
	register_engine_class_binding<Node3D>();
	register_engine_class_binding<CanvasItem>();
	register_engine_class_binding<Control>();
	register_engine_class_binding<Viewport>();
	register_engine_class_binding<Window>();
	// Resources the extension receives and casts to.
	register_engine_class_binding<Mesh>();
	register_engine_class_binding<PrimitiveMesh>();
	register_engine_class_binding<ArrayMesh>();
	register_engine_class_binding<Material>();
	register_engine_class_binding<BaseMaterial3D>();
	register_engine_class_binding<StandardMaterial3D>();
	register_engine_class_binding<TriangleMesh>();
	register_engine_class_binding<PackedScene>();
}

// The same, for the classes only the editor hands over.
static void register_editor_class_bindings()
{
	register_engine_class_binding<Node3DGizmo>();
	register_engine_class_binding<EditorNode3DGizmo>();
	register_engine_class_binding<EditorFileSystem>();
}

void initialize_gdextension_types(ModuleInitializationLevel p_level)
{
	if (p_level == MODULE_INITIALIZATION_LEVEL_EDITOR) {
		register_editor_class_bindings();
		// Only reached inside the Godot editor. "Internal" classes don't appear
		// in the editor's lists of node types.
		GDREGISTER_INTERNAL_CLASS(MujocoGeomGizmoPlugin);
		GDREGISTER_INTERNAL_CLASS(MujocoJointGizmoPlugin);
		GDREGISTER_INTERNAL_CLASS(MujocoInertialGizmoPlugin);
		GDREGISTER_INTERNAL_CLASS(MujocoEditorPlugin);
		EditorPlugins::add_by_type<MujocoEditorPlugin>();
		return;
	}
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
		return;
	}
	register_engine_class_bindings();
	prev_mujoco_log_handler = mju_setLogHandler(mujoco_log_handler);
	GDREGISTER_CLASS(MujocoWorld);
	GDREGISTER_ABSTRACT_CLASS(MujocoElement);
	GDREGISTER_CLASS(MujocoBody);
	GDREGISTER_CLASS(MujocoGeom);
	GDREGISTER_CLASS(MujocoJoint);
	GDREGISTER_CLASS(MujocoInertial);
	GDREGISTER_CLASS(MujocoDefault);
	GDREGISTER_CLASS(MujocoImporter);
}

void uninitialize_gdextension_types(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
		return;
	}
	mju_setLogHandler(prev_mujoco_log_handler);
	prev_mujoco_log_handler = nullptr;
}

extern "C"
{
	// Initialization
	GDExtensionBool GDE_EXPORT mujoco_physics_library_init(GDExtensionInterfaceGetProcAddress p_get_proc_address, GDExtensionClassLibraryPtr p_library, GDExtensionInitialization *r_initialization)
	{
		GDExtensionBinding::InitObject init_obj(p_get_proc_address, p_library, r_initialization);
		init_obj.register_initializer(initialize_gdextension_types);
		init_obj.register_terminator(uninitialize_gdextension_types);
		init_obj.set_minimum_library_initialization_level(MODULE_INITIALIZATION_LEVEL_SCENE);

		return init_obj.init();
	}
}