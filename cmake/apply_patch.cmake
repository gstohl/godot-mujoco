# Apply PATCH_FILE with `patch -p1` in CMAKE_CURRENT_SOURCE_DIR
# (FetchContent runs PATCH_COMMAND in the extracted source dir).
#
# Idempotent and strict:
#   - already applied (reverse dry-run succeeds)  -> skip, success
#   - applies cleanly (forward dry-run succeeds)  -> apply, success
#   - anything else (e.g. hunks no longer match a new MuJoCo release) -> fail,
#     so a stale patch can never be silently half-applied.
if(NOT PATCH_FILE)
    message(FATAL_ERROR "apply_patch.cmake: PATCH_FILE is required")
endif()

execute_process(
    COMMAND patch -p1 -R --dry-run -s -f -i "${PATCH_FILE}"
    RESULT_VARIABLE _rev_rc OUTPUT_QUIET ERROR_QUIET)
if(_rev_rc EQUAL 0)
    message(STATUS "Patch already applied: ${PATCH_FILE}")
    return()
endif()

execute_process(
    COMMAND patch -p1 --dry-run -f -i "${PATCH_FILE}"
    RESULT_VARIABLE _dry_rc
    OUTPUT_VARIABLE _dry_out
    ERROR_VARIABLE _dry_err)
if(NOT _dry_rc EQUAL 0)
    message(FATAL_ERROR "Patch does not apply cleanly (exit ${_dry_rc}): ${PATCH_FILE}\n"
        "${_dry_out}${_dry_err}\n"
        "The pinned MuJoCo sources changed; regenerate the patch for this version.")
endif()

execute_process(
    COMMAND patch -p1 -f -i "${PATCH_FILE}"
    RESULT_VARIABLE _rc
    OUTPUT_VARIABLE _out
    ERROR_VARIABLE _err)
message(STATUS "${_out}${_err}")
if(NOT _rc EQUAL 0)
    message(FATAL_ERROR "patch failed (exit ${_rc}): ${PATCH_FILE}")
endif()
