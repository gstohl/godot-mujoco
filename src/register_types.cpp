#include "register_types.h"

#include "mj_error.h"
#include "mj_visual.h"
#include "mj_world.h"

#include <gdextension_interface.h>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/defs.hpp>
#include <godot_cpp/godot.hpp>

using namespace godot;

void initialize_godot_mujoco_module(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
		return;
	}
	// The log handler is process-global; install once at scene init. It also
	// keeps MuJoCo fatal errors from terminating the process (see mj_error.h).
	gmj_install_log_handler();
	GDREGISTER_CLASS(MjWorld);
	GDREGISTER_CLASS(MjVisual);
}

void uninitialize_godot_mujoco_module(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
		return;
	}
	gmj_remove_log_handler();
}

extern "C" {
// GDExtension entry point referenced by godot_mujoco.gdextension.
GDExtensionBool GDE_EXPORT godot_mujoco_library_init(GDExtensionInterfaceGetProcAddress p_get_proc_address,
                                                     const GDExtensionClassLibraryPtr p_library,
                                                     GDExtensionInitialization *r_initialization) {
	godot::GDExtensionBinding::InitObject init_obj(p_get_proc_address, p_library, r_initialization);

	init_obj.register_initializer(initialize_godot_mujoco_module);
	init_obj.register_terminator(uninitialize_godot_mujoco_module);
	init_obj.set_minimum_library_initialization_level(MODULE_INITIALIZATION_LEVEL_SCENE);

	return init_obj.init();
}
}
