#ifndef GODOT_MUJOCO_MJ_ERROR_H
#define GODOT_MUJOCO_MJ_ERROR_H

#include <godot_cpp/variant/string.hpp>

#include <csetjmp>

// MuJoCo reports unrecoverable engine errors (stack/arena overflow, corrupt
// model, bad arguments) through mju_error(), which must not return: the default
// handler calls exit() and would take the whole Godot editor or game with it.
//
// gmj_install_log_handler() routes MuJoCo's log into Godot's console, and
// gmj_guarded() turns a fatal error raised inside its callback into a `false`
// return value by jumping out of MuJoCo back to the call site.
namespace godot {

// Install / remove the process-global MuJoCo log handler.
void gmj_install_log_handler();
void gmj_remove_log_handler();

// Message of the most recent fatal error caught by gmj_guarded() on this thread.
String gmj_last_fatal_error();

// setjmp() also saves the signal mask on Apple platforms and Android, which
// costs a system call per guarded call. The mask is never changed inside a
// guard, so use the variants that skip it there. (On glibc and Windows plain
// setjmp() already leaves the mask alone.)
#if defined(__APPLE__) || defined(__ANDROID__)
#define GMJ_SETJMP(env) _setjmp(env)
#define GMJ_LONGJMP(env, value) _longjmp(env, value)
#else
#define GMJ_SETJMP(env) setjmp(env)
#define GMJ_LONGJMP(env, value) longjmp(env, value)
#endif

// Internal: one active guard per nested gmj_guarded() call on this thread.
struct GmjErrorGuard {
	std::jmp_buf env;
	GmjErrorGuard *prev;
};
GmjErrorGuard *&gmj_error_guard_top();

// Run `fn` (which calls into MuJoCo) and return false if MuJoCo raised a fatal
// error. The jump out of MuJoCo skips destructors of everything created inside
// `fn`, so `fn` must only make plain MuJoCo calls on already-prepared
// arguments: no Godot objects, strings or containers may be created inside it.
//
// After a `false` return the mjData passed to the failing call is in an
// undefined state and must be reset or freed before it is used again.
template <typename F>
bool gmj_guarded(F &&fn) {
	GmjErrorGuard guard;
	GmjErrorGuard *&top = gmj_error_guard_top();
	guard.prev = top;
	top = &guard;
	if (GMJ_SETJMP(guard.env) == 0) {
		fn();
		gmj_error_guard_top() = guard.prev;
		return true;
	}
	gmj_error_guard_top() = guard.prev;
	return false;
}

} // namespace godot

#endif // GODOT_MUJOCO_MJ_ERROR_H
