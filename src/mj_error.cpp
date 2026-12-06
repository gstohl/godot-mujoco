#include "mj_error.h"

#include <godot_cpp/variant/utility_functions.hpp>

#include <mujoco/mujoco.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace godot {

// Plain buffers only: the handler leaves through longjmp, so nothing with a
// destructor may be alive in it when it jumps.
static thread_local GmjErrorGuard *tls_guard = nullptr;
static thread_local char tls_fatal_message[1024] = {0};

GmjErrorGuard *&gmj_error_guard_top() {
	return tls_guard;
}

String gmj_last_fatal_error() {
	return String::utf8(tls_fatal_message);
}

// Route MuJoCo's log messages into Godot's console instead of stdout /
// MUJOCO_LOG.TXT so warnings and errors are visible in the editor Output panel.
static void gmj_log_handler(const mjLogMessage *msg) {
	if (msg == nullptr) {
		return;
	}

	if (msg->level >= mjLOG_ERROR) {
		// Fatal: MuJoCo expects this handler not to return. Returning would
		// resume the engine in the middle of the failed operation.
		GmjErrorGuard *guard = tls_guard;
		if (guard != nullptr) {
			strncpy(tls_fatal_message, msg->subject, sizeof(tls_fatal_message) - 1);
			tls_fatal_message[sizeof(tls_fatal_message) - 1] = '\0';
			// The caller of gmj_guarded() reports the message.
			GMJ_LONGJMP(guard->env, 1);
		}
		// No guard on this thread: there is nowhere safe to resume, so stop
		// with a clear message rather than corrupt memory.
		fprintf(stderr, "MuJoCo fatal error outside a guarded call: %s\n", msg->subject);
		{
			const String text =
			        String("MuJoCo fatal error outside a guarded call: ") + String::utf8(msg->subject);
			UtilityFunctions::push_error(text);
		}
		abort();
	}

	// Info / debug messages are opt-in per topic, as with MuJoCo's own handler
	// (otherwise every load prints compile timings).
	if (msg->level < mjLOG_WARNING && msg->topic > 0) {
		const mjLogConfig config = mju_getLogConfig();
		if ((config.topics & (1 << (msg->topic - 1))) == 0) {
			return;
		}
	}

	String text = String::utf8(msg->subject);
	if (msg->body != nullptr && msg->body[0] != '\0') {
		text += "\n";
		text += String::utf8(msg->body);
	}
	if (msg->level == mjLOG_WARNING) {
		UtilityFunctions::push_warning("MuJoCo: " + text);
	} else {
		UtilityFunctions::print("MuJoCo: " + text);
	}
}

void gmj_install_log_handler() {
	mju_setLogHandler(gmj_log_handler);
}

void gmj_remove_log_handler() {
	mju_setLogHandler(nullptr);
}

} // namespace godot
