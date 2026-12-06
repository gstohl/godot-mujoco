cmake_minimum_required(VERSION 3.24)

# macOS desktop builds are universal (arm64 + x86_64) by default, matching the
# official universal2 MuJoCo runtime and the single `macos-universal` entry in
# the addon manifest. Must be set before project(). Cross builds (iOS via
# CMAKE_SYSTEM_NAME, Android via a toolchain file) are left alone.
if(CMAKE_HOST_APPLE AND NOT CMAKE_SYSTEM_NAME AND NOT CMAKE_TOOLCHAIN_FILE
        AND NOT DEFINED CMAKE_OSX_ARCHITECTURES)
    set(CMAKE_OSX_ARCHITECTURES "arm64;x86_64" CACHE STRING "macOS architectures")
endif()

project(godot_mujoco_gdextension LANGUAGES C CXX)

# Single-config generators (Makefiles, Ninja) compile with no optimization at
# all when CMAKE_BUILD_TYPE is empty, which makes a plain `cmake -S . -B build`
# produce a several times slower extension. Default to an optimized build;
# pass -DCMAKE_BUILD_TYPE=Debug (or RelWithDebInfo) to debug the extension.
get_property(_gmj_multi_config GLOBAL PROPERTY GENERATOR_IS_MULTI_CONFIG)
if(NOT _gmj_multi_config AND NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type (Release, RelWithDebInfo, Debug)" FORCE)
    message(STATUS "CMAKE_BUILD_TYPE not set; defaulting to Release")
endif()

include(FetchContent)

# ---------------------------------------------------------------------------
# Options
# ---------------------------------------------------------------------------
set(MUJOCO_VERSION "4.1.0" CACHE STRING "MuJoCo release version to fetch")
set(GODOT_CPP_TAG "godot-4.5-stable" CACHE STRING "godot-cpp git tag to build against")

# Where the built extension + MuJoCo runtime are staged so the demo project
# (and any exported game) can load them with zero manual steps.
# Each platform gets its own subfolder (bin/linux-x86_64, bin/macos-universal,
# ...) because the MuJoCo runtime has the same file name on several of them, and
# a release zip carries every platform side by side.
set(GMJ_ADDON_BIN "${CMAKE_CURRENT_SOURCE_DIR}/demo/addons/godot_mujoco/bin"
    CACHE PATH "Directory that receives the per-platform binary subfolders")

if(ANDROID)
    set(GMJ_PLATFORM_DIR "android-arm64")
elseif(CMAKE_SYSTEM_NAME STREQUAL "iOS")
    set(GMJ_PLATFORM_DIR "ios-arm64")
elseif(CMAKE_SYSTEM_NAME STREQUAL "Darwin")
    set(GMJ_PLATFORM_DIR "macos-universal")
elseif(CMAKE_SYSTEM_NAME STREQUAL "Windows")
    set(GMJ_PLATFORM_DIR "windows-x86_64")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
    set(GMJ_PLATFORM_DIR "linux-arm64")
else()
    set(GMJ_PLATFORM_DIR "linux-x86_64")
endif()
set(GMJ_STAGE_DIR "${GMJ_ADDON_BIN}/${GMJ_PLATFORM_DIR}")

# Desktop uses official prebuilts. Android / iOS have none, so those toolchains
# always compile the simulation core from source (no OpenGL / GLFW / simulate).
set(GMJ_MOBILE OFF)
if(ANDROID OR CMAKE_SYSTEM_NAME STREQUAL "iOS")
    set(GMJ_MOBILE ON)
endif()

option(GMJ_BUILD_MUJOCO_FROM_SOURCE
    "Build MuJoCo from source instead of official desktop prebuilts"
    ${GMJ_MOBILE})
if(GMJ_MOBILE)
    set(GMJ_BUILD_MUJOCO_FROM_SOURCE ON)
endif()

option(GMJ_ALLOW_UNVERIFIED "Allow fetching a MuJoCo archive that has no pinned checksum" OFF)
option(GMJ_BUILD_CORE_SMOKE
    "Build the standalone MuJoCo core smoke executable (auto-on for mobile)"
    ${GMJ_MOBILE})

# Keep the addon manifest's SONAME in lockstep with MUJOCO_VERSION.
configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/godot_mujoco.gdextension.in"
    "${CMAKE_CURRENT_SOURCE_DIR}/demo/addons/godot_mujoco/godot_mujoco.gdextension"
    @ONLY
    NEWLINE_STYLE UNIX)

# ---------------------------------------------------------------------------
# MuJoCo: from-source (mobile / opt-in) or official prebuilt (desktop)
# ---------------------------------------------------------------------------
set(GMJ_MUJOCO_FROM_SOURCE_TARGET FALSE)

if(GMJ_BUILD_MUJOCO_FROM_SOURCE)
    # Source tarball (not the desktop binary archive), pinned per version.
    set(_mj_src_url
        "https://github.com/google-deepmind/mujoco/archive/refs/tags/${MUJOCO_VERSION}.tar.gz")
    if(MUJOCO_VERSION STREQUAL "4.1.0")
        set(_mj_src_hash "SHA256=9d99e3066fa5901b6cdaf98efd768779b1f6fff18d2f4765ee30f8e2f374b59e")
    elseif(MUJOCO_VERSION STREQUAL "4.0.1")
        set(_mj_src_hash "SHA256=a1ccbe11674d09c4201067fca4d9954b1e4b0904cccdca991e21428e73d7db43")
    elseif(MUJOCO_VERSION STREQUAL "3.12.0")
        set(_mj_src_hash "SHA256=9faa979982c3e924e8aaff3b16983bba3a1ab19c81f4f73178ae9c2ea25e467d")
    endif()
    if(NOT DEFINED _mj_src_hash AND NOT GMJ_ALLOW_UNVERIFIED)
        message(FATAL_ERROR "No pinned checksum for MuJoCo source ${MUJOCO_VERSION}. "
            "Add its SHA-256 to CMakeLists.txt, or pass -DGMJ_ALLOW_UNVERIFIED=ON.")
    endif()

    # Simulation core only — no viewer, samples, tests, USD, or Filament.
    # Classic mjr_* still compiles (GLAD, runtime-loaded GL); we never call it.
    set(MUJOCO_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(MUJOCO_BUILD_SIMULATE OFF CACHE BOOL "" FORCE)
    set(MUJOCO_BUILD_STUDIO OFF CACHE BOOL "" FORCE)
    set(MUJOCO_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(MUJOCO_TEST_PYTHON_UTIL OFF CACHE BOOL "" FORCE)
    set(MUJOCO_WITH_USD OFF CACHE BOOL "" FORCE)
    set(MUJOCO_USE_FILAMENT OFF CACHE BOOL "" FORCE)
    set(MUJOCO_BUILD_MACOS_FRAMEWORKS OFF CACHE BOOL "" FORCE)
    set(MUJOCO_ENABLE_AVX OFF CACHE BOOL "" FORCE)
    set(MUJOCO_ENABLE_AVX_INTRINSICS OFF CACHE BOOL "" FORCE)
    # LTO of the whole engine is slow and brittle on NDK/Xcode; desktop prebuilts
    # already ship optimized. Keep source builds incremental and CI-friendly.
    set(MUJOCO_ENABLE_LTO OFF CACHE BOOL "" FORCE)
    # qhull (a MuJoCo dep) otherwise builds CLI tools. On iOS those become
    # MACOSX_BUNDLE executables and CMake errors on `install(TARGETS)` without
    # a BUNDLE DESTINATION. We only need qhullstatic_r.
    set(BUILD_APPLICATIONS OFF CACHE BOOL "" FORCE)
    set(QHULL_ENABLE_TESTING OFF CACHE BOOL "" FORCE)
    if(CMAKE_SYSTEM_NAME STREQUAL "iOS")
        set(CMAKE_MACOSX_BUNDLE OFF CACHE BOOL "" FORCE)
    endif()

    set(_mj_mobile_patch "${CMAKE_CURRENT_SOURCE_DIR}/cmake/patches/mujoco-mobile.patch")
    # posix_memalign + localtime_r: official sources assume desktop C11/POSIX.
    # apply_patch.cmake treats "already applied" as success so reconfigure is idempotent.
    set(_mj_patch_cmd ${CMAKE_COMMAND} -D PATCH_FILE=${_mj_mobile_patch}
        -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/apply_patch.cmake")
    if(DEFINED _mj_src_hash)
        FetchContent_Declare(mujoco_src URL "${_mj_src_url}" URL_HASH "${_mj_src_hash}"
            DOWNLOAD_EXTRACT_TIMESTAMP TRUE
            PATCH_COMMAND ${_mj_patch_cmd})
    else()
        FetchContent_Declare(mujoco_src URL "${_mj_src_url}" DOWNLOAD_EXTRACT_TIMESTAMP TRUE
            PATCH_COMMAND ${_mj_patch_cmd})
    endif()
    FetchContent_MakeAvailable(mujoco_src)

    if(NOT TARGET mujoco)
        message(FATAL_ERROR "MuJoCo source build did not create a 'mujoco' target")
    endif()
    set(GMJ_MUJOCO_FROM_SOURCE_TARGET TRUE)
    set(MUJOCO_INCLUDE_DIR "${mujoco_src_SOURCE_DIR}/include")
    set(MUJOCO_LINK_LIB mujoco)
    message(STATUS "MuJoCo from source: ${mujoco_src_SOURCE_DIR}")
else()
    set(_mj_base "https://github.com/google-deepmind/mujoco/releases/download/${MUJOCO_VERSION}")

    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
            set(_mj_asset "mujoco-${MUJOCO_VERSION}-linux-aarch64.tar.gz")
        else()
            set(_mj_asset "mujoco-${MUJOCO_VERSION}-linux-x86_64.tar.gz")
        endif()
    elseif(CMAKE_SYSTEM_NAME STREQUAL "Windows")
        set(_mj_asset "mujoco-${MUJOCO_VERSION}-windows-x86_64.zip")
    elseif(CMAKE_SYSTEM_NAME STREQUAL "Darwin")
        # The macOS release is a universal2 .dmg holding mujoco.framework. CMake
        # cannot extract a .dmg, so it is downloaded (checksum-verified) and
        # unpacked by scripts/extract_mujoco_macos.sh further down.
        set(_mj_asset "mujoco-${MUJOCO_VERSION}-macos-universal2.dmg")
    endif()

    # Pinned SHA-256 checksums per (version, asset) for supply-chain integrity.
    if(MUJOCO_VERSION STREQUAL "4.1.0")
        if(_mj_asset MATCHES "linux-x86_64")
            set(_mj_hash "SHA256=37ccefc17bbd880239337c1a51622140b19287769130acb619ceccf921eae8a7")
        elseif(_mj_asset MATCHES "linux-aarch64")
            set(_mj_hash "SHA256=622b605b48805efc24ddc536d5e4bddcd555840290823f96e0ae5070c213b2af")
        elseif(_mj_asset MATCHES "windows-x86_64")
            set(_mj_hash "SHA256=1c5c6ec5da048e242082ea794e92fc52fe4bb0e90f4cf474407b233edc52e748")
        elseif(_mj_asset MATCHES "macos-universal2")
            set(_mj_hash "SHA256=d32ee72dbb63a9a3e40947fabe89d8f16f19c8709c8a7e18ad43797b0ce4e699")
        endif()
    elseif(MUJOCO_VERSION STREQUAL "4.0.1")
        if(_mj_asset MATCHES "linux-x86_64")
            set(_mj_hash "SHA256=8df1308b2900a4ed6c18717ebbc9d66d53ab3fe7a4da860a7d5b21f94607299d")
        elseif(_mj_asset MATCHES "linux-aarch64")
            set(_mj_hash "SHA256=e16dc0ed24d31279bce674bd03b9f8ef75f209d1189befe67b7c3b366978a6b3")
        elseif(_mj_asset MATCHES "windows-x86_64")
            set(_mj_hash "SHA256=abe3104a2ae0ca18a4b50fa1e79aaf57699496c7ee78ec7214104a0d1593fc75")
        elseif(_mj_asset MATCHES "macos-universal2")
            set(_mj_hash "SHA256=2616bb30cf48e5603e09f42ef7898e1302c2f99cdaaea650714f0fcfa3b57722")
        endif()
    elseif(MUJOCO_VERSION STREQUAL "3.12.0")
        if(_mj_asset MATCHES "linux-x86_64")
            set(_mj_hash "SHA256=a9367911e6d5eaeade17c2197304687421c1fc932cdf7bcd4cb8cfaf0374dcb2")
        elseif(_mj_asset MATCHES "linux-aarch64")
            set(_mj_hash "SHA256=08fd5627a2ef7d5a42580c40e014ab2c1a644f082010c584ca361a3ed8cad838")
        elseif(_mj_asset MATCHES "windows-x86_64")
            set(_mj_hash "SHA256=ffe071c2747dd9513a1c59e7d2428bb678d887f9edec9eb9674b4288a248a8e9")
        elseif(_mj_asset MATCHES "macos-universal2")
            set(_mj_hash "SHA256=8410882d724c3637b935dc0482b0de90efed44b17bbcfcb4a165ee46285a4865")
        endif()
    endif()

    # Allow pointing at a pre-extracted MuJoCo (an offline / custom-version
    # escape hatch).
    if(DEFINED GMJ_MUJOCO_ROOT AND NOT GMJ_MUJOCO_ROOT STREQUAL "")
        set(mujoco_SOURCE_DIR "${GMJ_MUJOCO_ROOT}")
    elseif(_mj_asset STREQUAL "")
        message(FATAL_ERROR "No MuJoCo archive is available for this platform "
            "(${CMAKE_SYSTEM_NAME}/${CMAKE_SYSTEM_PROCESSOR}). Pass "
            "-DGMJ_MUJOCO_ROOT=/path/to/extracted/mujoco or "
            "-DGMJ_BUILD_MUJOCO_FROM_SOURCE=ON.")
    else()
        if(NOT DEFINED _mj_hash AND NOT GMJ_ALLOW_UNVERIFIED)
            message(FATAL_ERROR "No pinned checksum for '${_mj_asset}'. Add its SHA-256 to CMakeLists.txt, "
                "or pass -DGMJ_ALLOW_UNVERIFIED=ON to fetch it unverified.")
        endif()
        if(CMAKE_SYSTEM_NAME STREQUAL "Darwin")
            # Download the .dmg, then mount it and lay the framework out as
            # include/mujoco + lib/libmujoco.<ver>.dylib (see the script).
            set(_mj_dmg "${CMAKE_BINARY_DIR}/_deps/${_mj_asset}")
            set(mujoco_SOURCE_DIR "${CMAKE_BINARY_DIR}/_deps/mujoco-macos-${MUJOCO_VERSION}")
            if(NOT EXISTS "${mujoco_SOURCE_DIR}/lib/libmujoco.${MUJOCO_VERSION}.dylib")
                if(DEFINED _mj_hash)
                    string(REPLACE "SHA256=" "" _mj_sha "${_mj_hash}")
                    file(DOWNLOAD "${_mj_base}/${_mj_asset}" "${_mj_dmg}"
                        EXPECTED_HASH SHA256=${_mj_sha} STATUS _mj_dl_status)
                else()
                    file(DOWNLOAD "${_mj_base}/${_mj_asset}" "${_mj_dmg}" STATUS _mj_dl_status)
                endif()
                list(GET _mj_dl_status 0 _mj_dl_code)
                if(NOT _mj_dl_code EQUAL 0)
                    message(FATAL_ERROR "Downloading ${_mj_asset} failed: ${_mj_dl_status}")
                endif()
                execute_process(
                    COMMAND bash "${CMAKE_CURRENT_SOURCE_DIR}/scripts/extract_mujoco_macos.sh"
                        "${_mj_dmg}" "${mujoco_SOURCE_DIR}" "${MUJOCO_VERSION}"
                    RESULT_VARIABLE _mj_extract_rc)
                if(NOT _mj_extract_rc EQUAL 0)
                    message(FATAL_ERROR "Could not extract ${_mj_asset} "
                        "(scripts/extract_mujoco_macos.sh exited ${_mj_extract_rc}).")
                endif()
            endif()
        else()
            if(DEFINED _mj_hash)
                FetchContent_Declare(mujoco URL "${_mj_base}/${_mj_asset}" URL_HASH "${_mj_hash}"
                    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
            else()
                FetchContent_Declare(mujoco URL "${_mj_base}/${_mj_asset}" DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
            endif()
            FetchContent_MakeAvailable(mujoco)
        endif()
    endif()

    set(MUJOCO_INCLUDE_DIR "${mujoco_SOURCE_DIR}/include")
    # The extracted macOS runtime only has the versioned dylib (no linker-name
    # symlink), so accept that file name as well.
    find_library(MUJOCO_LINK_LIB NAMES mujoco "libmujoco.${MUJOCO_VERSION}.dylib"
        PATHS "${mujoco_SOURCE_DIR}/lib" NO_DEFAULT_PATH)

    if(NOT MUJOCO_LINK_LIB)
        message(FATAL_ERROR "Could not locate MuJoCo library under ${mujoco_SOURCE_DIR}/lib")
    endif()
    message(STATUS "MuJoCo include: ${MUJOCO_INCLUDE_DIR}")
    message(STATUS "MuJoCo library: ${MUJOCO_LINK_LIB}")
endif()

# godot-cpp maps CMAKE_SYSTEM_PROCESSOR -> the `.arm64` suffix. iOS toolchains
# often leave it empty, which produced `libgodot_mujoco.ios.template_debug..dylib`.
if(CMAKE_SYSTEM_NAME STREQUAL "iOS" AND (NOT CMAKE_SYSTEM_PROCESSOR OR CMAKE_SYSTEM_PROCESSOR STREQUAL ""))
    set(CMAKE_SYSTEM_PROCESSOR arm64)
endif()

# ---------------------------------------------------------------------------
# Auto-fetch godot-cpp and build the C++ bindings
# ---------------------------------------------------------------------------
FetchContent_Declare(godot-cpp
    GIT_REPOSITORY https://github.com/godotengine/godot-cpp.git
    GIT_TAG ${GODOT_CPP_TAG}
    GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(godot-cpp)

# ---------------------------------------------------------------------------
# The GDExtension itself
# ---------------------------------------------------------------------------
add_library(godot_mujoco SHARED
    src/register_types.cpp
    src/mj_error.cpp
    src/mj_world.cpp
    src/mj_world_model.cpp
    src/mj_visual.cpp)

target_link_libraries(godot_mujoco PRIVATE godot-cpp "${MUJOCO_LINK_LIB}")
target_include_directories(godot_mujoco PRIVATE "${MUJOCO_INCLUDE_DIR}")

get_target_property(GODOTCPP_SUFFIX godot-cpp GODOTCPP_SUFFIX)

set_target_properties(godot_mujoco PROPERTIES
    CXX_STANDARD 17
    CXX_EXTENSIONS OFF
    POSITION_INDEPENDENT_CODE ON
    PREFIX "lib"
    OUTPUT_NAME "godot_mujoco${GODOTCPP_SUFFIX}"
    # Stage with only the relocatable RPATH ($ORIGIN/@loader_path), never the
    # absolute build path, so the bundled runtime is fully portable.
    BUILD_WITH_INSTALL_RPATH TRUE)

# Resolve the bundled MuJoCo runtime next to the extension so no LD_LIBRARY_PATH
# / DYLD_LIBRARY_PATH / PATH tweaks are ever required.
if(APPLE)
    set_target_properties(godot_mujoco PROPERTIES
        BUILD_RPATH "@loader_path"
        INSTALL_RPATH "@loader_path")
elseif(UNIX)
    set_target_properties(godot_mujoco PROPERTIES
        BUILD_RPATH "$ORIGIN"
        INSTALL_RPATH "$ORIGIN")
endif()

# ---------------------------------------------------------------------------
# Standalone MuJoCo core smoke (no Godot). Used to prove the from-source
# simulation core on Android via adb, and as a link test on iOS.
# ---------------------------------------------------------------------------
if(GMJ_BUILD_CORE_SMOKE OR GMJ_MOBILE)
    add_executable(gmj_core_smoke src/mobile_core_smoke.cpp)
    target_link_libraries(gmj_core_smoke PRIVATE "${MUJOCO_LINK_LIB}")
    target_include_directories(gmj_core_smoke PRIVATE "${MUJOCO_INCLUDE_DIR}")
    set_target_properties(gmj_core_smoke PROPERTIES
        CXX_STANDARD 17
        CXX_EXTENSIONS OFF)
    if(ANDROID)
        # PIE executable that `adb push` + `adb shell` can run on a device/emulator.
        target_link_options(gmj_core_smoke PRIVATE -pie)
    endif()
endif()

# ---------------------------------------------------------------------------
# Stage the extension + MuJoCo runtime into the addon bin/<platform> folder
# ---------------------------------------------------------------------------
add_custom_command(TARGET godot_mujoco POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "${GMJ_STAGE_DIR}"
    COMMAND ${CMAKE_COMMAND} -E copy "$<TARGET_FILE:godot_mujoco>" "${GMJ_STAGE_DIR}/"
    COMMENT "Staging godot_mujoco extension into ${GMJ_STAGE_DIR}")

if(GMJ_MUJOCO_FROM_SOURCE_TARGET)
    add_custom_command(TARGET godot_mujoco POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy "$<TARGET_FILE:mujoco>"
            "${GMJ_STAGE_DIR}/$<TARGET_FILE_NAME:mujoco>"
        COMMENT "Bundling MuJoCo runtime from source")
    # Also drop the unversioned linker name so the .gdextension dependency path
    # stays stable across patch versions when the SONAME file is a symlink.
    add_custom_command(TARGET godot_mujoco POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy "$<TARGET_FILE:mujoco>"
            "${GMJ_STAGE_DIR}/$<TARGET_LINKER_FILE_NAME:mujoco>"
        COMMENT "Bundling MuJoCo linker-name copy")
    if(TARGET gmj_core_smoke)
        add_custom_command(TARGET gmj_core_smoke POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E make_directory "${GMJ_STAGE_DIR}"
            COMMAND ${CMAKE_COMMAND} -E copy "$<TARGET_FILE:gmj_core_smoke>"
                "${GMJ_STAGE_DIR}/"
            COMMENT "Staging gmj_core_smoke")
    endif()
    if(ANDROID AND DEFINED CMAKE_ANDROID_NDK)
        # Needed by adb-run of gmj_core_smoke; Godot's Android export also ships it.
        set(_gmj_libcxx "${CMAKE_ANDROID_NDK}/toolchains/llvm/prebuilt/linux-x86_64/sysroot/usr/lib/aarch64-linux-android/libc++_shared.so")
        if(CMAKE_HOST_SYSTEM_NAME STREQUAL "Darwin")
            set(_gmj_libcxx "${CMAKE_ANDROID_NDK}/toolchains/llvm/prebuilt/darwin-x86_64/sysroot/usr/lib/aarch64-linux-android/libc++_shared.so")
            if(NOT EXISTS "${_gmj_libcxx}")
                set(_gmj_libcxx "${CMAKE_ANDROID_NDK}/toolchains/llvm/prebuilt/darwin-aarch64/sysroot/usr/lib/aarch64-linux-android/libc++_shared.so")
            endif()
        endif()
        if(EXISTS "${_gmj_libcxx}")
            add_custom_command(TARGET godot_mujoco POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy "${_gmj_libcxx}" "${GMJ_STAGE_DIR}/libc++_shared.so"
                COMMENT "Bundling NDK libc++_shared.so")
        endif()
    endif()
else()
    file(GLOB MUJOCO_RUNTIME_FILES
        "${mujoco_SOURCE_DIR}/lib/*.so*"
        "${mujoco_SOURCE_DIR}/lib/*.dylib"
        "${mujoco_SOURCE_DIR}/bin/*.dll"
        "${mujoco_SOURCE_DIR}/lib/*.dll")
    foreach(_rt IN LISTS MUJOCO_RUNTIME_FILES)
        add_custom_command(TARGET godot_mujoco POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy "${_rt}" "${GMJ_STAGE_DIR}/"
            COMMENT "Bundling MuJoCo runtime: ${_rt}")
    endforeach()
endif()

# Stage MuJoCo's license texts next to the runtime they cover, so a packaged
# addon (scripts/package_addon.sh) can ship them with the binaries.
if(GMJ_MUJOCO_FROM_SOURCE_TARGET)
    set(_gmj_mj_docs_dir "${mujoco_src_SOURCE_DIR}")
else()
    set(_gmj_mj_docs_dir "${mujoco_SOURCE_DIR}")
endif()
foreach(_doc LICENSE THIRD_PARTY_NOTICES)
    if(EXISTS "${_gmj_mj_docs_dir}/${_doc}")
        add_custom_command(TARGET godot_mujoco POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy "${_gmj_mj_docs_dir}/${_doc}"
                "${GMJ_STAGE_DIR}/MUJOCO_${_doc}.txt"
            COMMENT "Staging MuJoCo ${_doc}")
    endif()
endforeach()
