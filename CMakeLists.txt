cmake_minimum_required(VERSION 3.24)
project(CyKine VERSION 0.3.0 LANGUAGES CXX)

# The version is written twice (here and in Version.h, which consumers read without CMake): refuse
# to configure when they differ.
file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/include/cykine/core/Version.h" _cykine_version_line
     REGEX "^#define CYKINE_VERSION_STRING ")
string(REGEX REPLACE "^#define CYKINE_VERSION_STRING \"([^\"]*)\".*" "\\1" _cykine_header_version "${_cykine_version_line}")
if(NOT _cykine_header_version STREQUAL PROJECT_VERSION)
    message(FATAL_ERROR "CyKine: Version.h says ${_cykine_header_version}, project() says ${PROJECT_VERSION}")
endif()

if(CMAKE_GENERATOR_PLATFORM STREQUAL "ARM64EC" OR CMAKE_CXX_COMPILER_ARCHITECTURE_ID STREQUAL "ARM64EC")
    message(FATAL_ERROR "ARM64EC requires a dedicated CyKine ABI/dispatch implementation")
endif()

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
include(cmake/SimdTargets.cmake)

# ---------------------------------------------------------------------------
# Options (all validation targets are opt-in)
# ---------------------------------------------------------------------------
option(CYKINE_DETERMINISTIC "Strict IEEE-754 floating point (/fp:strict, -ffp-contract=off)" ON)
option(CYKINE_ENABLE_SIMD "Build architecture-specific SIMD kernels" ON)
option(CYKINE_ENABLE_AVX512 "Build optional x64 AVX-512 kernels" ON)
option(CYKINE_ENABLE_SVE "Build optional AArch64 SVE kernels when the compiler supports them" ON)
option(CYKINE_BUILD_COOK "Build CyKine::Cook (compression, baking, motion database)" ON)
option(CYKINE_BUILD_GLTF "Build optional CyKine::Gltf importer (vendored cgltf, MIT)" OFF)
option(CYKINE_ENABLE_CYPHYS "Build optional CyKine::CyphysBridge on Cyphys::Runtime" OFF)
option(CYKINE_BUILD_EXAMPLES "Build CyKine examples" OFF)
option(CYKINE_BUILD_TESTS "Build CyKine contract and regression tests" OFF)
option(CYKINE_BUILD_MEASUREMENTS "Build CyKine benchmark measurements" OFF)
option(CYKINE_SANITIZE_ADDRESS "Enable AddressSanitizer for validation builds" OFF)
option(CYKINE_SANITIZE_THREAD "Enable ThreadSanitizer for validation builds (GCC / Clang)" OFF)
option(CYKINE_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)
option(CYKINE_TRACE "Instrument CyKine with the application's shared CyInsightLib runtime" OFF)
option(CYKINE_TRACE_FETCH "Fetch the pinned CyInsightLib runtime when tracing needs it" ON)
include(cmake/CyKineTrace.cmake)

function(cykine_apply_trace target_name)
    target_include_directories(${target_name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_compile_definitions(${target_name} PRIVATE CYKINE_TRACE_ENABLED=$<BOOL:${CYKINE_TRACE}>)
    if(CYKINE_TRACE)
        target_link_libraries(${target_name} PRIVATE CyInsightLib::CyInsightLib)
    endif()
endfunction()

set(CYKINE_SLANG_DIR "" CACHE PATH "Optional Slang SDK root (bin/slangc) used to validate shared headers and shaders")
set(_cykine_slang_hints)
foreach(_cyk_root IN ITEMS "${CYKINE_SLANG_DIR}" "$ENV{SLANG_DIR}" "$ENV{VULKAN_SDK}")
    if(_cyk_root)
        list(APPEND _cykine_slang_hints "${_cyk_root}/bin" "${_cyk_root}/Bin" "${_cyk_root}")
    endif()
endforeach()
find_program(CYKINE_SLANGC_EXECUTABLE NAMES slangc slangc.exe HINTS ${_cykine_slang_hints})

if(CYKINE_SANITIZE_THREAD AND (MSVC OR CYKINE_SANITIZE_ADDRESS))
    message(FATAL_ERROR "CYKINE_SANITIZE_THREAD needs GCC or Clang and excludes CYKINE_SANITIZE_ADDRESS")
endif()
if(CYKINE_BUILD_GLTF AND NOT CYKINE_BUILD_COOK)
    message(FATAL_ERROR "CYKINE_BUILD_GLTF requires CYKINE_BUILD_COOK")
endif()

function(cykine_apply_compiler_flags target_name)
    if(MSVC)
        target_compile_options(${target_name} PRIVATE /W4 /wd4324 /permissive- /utf-8 /Zc:__cplusplus)
        target_compile_definitions(${target_name} PRIVATE _CRT_SECURE_NO_WARNINGS)
        if(CYKINE_DETERMINISTIC)
            target_compile_options(${target_name} PRIVATE /fp:strict)
        endif()
        if(CYKINE_WARNINGS_AS_ERRORS)
            target_compile_options(${target_name} PRIVATE /WX)
        endif()
    else()
        target_compile_options(${target_name} PRIVATE -Wall -Wextra -Wpedantic)
        if(CYKINE_DETERMINISTIC)
            target_compile_options(${target_name} PRIVATE -fno-fast-math -ffp-contract=off)
        endif()
        if(CYKINE_WARNINGS_AS_ERRORS)
            target_compile_options(${target_name} PRIVATE -Werror)
        endif()
    endif()
    set_target_properties(${target_name} PROPERTIES CXX_EXTENSIONS OFF)
endfunction()

function(cykine_apply_sanitizer target_name)
    if(CYKINE_SANITIZE_THREAD AND TARGET ${target_name})
        target_compile_options(${target_name} PRIVATE -fsanitize=thread -fno-omit-frame-pointer)
        target_link_options(${target_name} PRIVATE -fsanitize=thread)
    endif()
    if(CYKINE_SANITIZE_ADDRESS AND TARGET ${target_name})
        if(MSVC)
            target_compile_options(${target_name} PRIVATE /fsanitize=address /Zi)
            target_link_options(${target_name} PRIVATE /DEBUG /INCREMENTAL:NO)
        else()
            target_compile_options(${target_name} PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
            target_link_options(${target_name} PRIVATE -fsanitize=address,undefined)
        endif()
    endif()
endfunction()

# Windows has no run path: an executable linked to the shared CySkalyr / CySokl gets a copy
# of their DLLs next to it (nothing is copied with the static libraries).
function(cykine_copy_runtime_dlls target_name)
    if(WIN32)
        add_custom_command(TARGET ${target_name} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E
                $<IF:$<BOOL:$<TARGET_RUNTIME_DLLS:${target_name}>>,copy_if_different,true>
                $<TARGET_RUNTIME_DLLS:${target_name}> $<TARGET_FILE_DIR:${target_name}>
            COMMAND_EXPAND_LISTS)
    endif()
endfunction()

# ---------------------------------------------------------------------------
# Cyngine base: CySkalyr (maths) and, through it, CySokl (base types).
# Use the same flavour everywhere (static or shared): a shared CySkalyr requires a shared
# CySokl, and a process must not mix the two.
# ---------------------------------------------------------------------------
find_package(CySkalyr 0.12.0 CONFIG REQUIRED)
message(STATUS "CyKine: CySkalyr ${CySkalyr_VERSION} (${CySkalyr_DIR}), CySokl ${CySokl_VERSION} (${CySokl_DIR})")

# ---------------------------------------------------------------------------
# CyKine::Core — runtime on the Cyngine base (CySkalyr, CySokl), no other dependency
# ---------------------------------------------------------------------------
add_library(CyKineCore STATIC
    src/core/Cpu.cpp
    src/core/CoreRuntime.cpp
    src/skeleton/Skeleton.cpp
    src/skeleton/Pose.cpp
    src/clip/AnimClip.cpp
    src/clip/ClipSampler.cpp
    src/clip/AnimNotifies.cpp
    src/cook/BinaryCodec.cpp
    # Jalon 1 - graph & locomotion
    src/graph/Blending.cpp
    src/graph/BlendSpace.cpp
    src/graph/Inertializer.cpp
    src/graph/StateMachine.cpp
    src/graph/AnimGraph.cpp
    src/locomotion/MotionDatabase.cpp
    src/locomotion/MotionMatcher.cpp
    # Jalon 2 - rigging
    src/rigging/IkSolvers.cpp
    src/rigging/FootLock.cpp
    src/rigging/SecondaryMotion.cpp
    src/rigging/FacialRig.cpp
    src/skeleton/Retargeting.cpp
    # Jalon 3 - physical animation
    src/physical/PhysicalProfile.cpp
    src/physical/BalanceController.cpp
    src/physical/ReflexBehaviors.cpp
    src/physical/RagdollTransition.cpp
    # Jalon 4 - unified tiers
    src/tiers/BatAtlas.cpp
    src/tiers/VatAtlas.cpp
    src/tiers/Skinning.cpp
    src/tiers/AnimTierManager.cpp
    src/tiers/OnDemandPromoter.cpp
)
add_library(CyKine::Core ALIAS CyKineCore)
set_target_properties(CyKineCore PROPERTIES
    EXPORT_NAME Core
    POSITION_INDEPENDENT_CODE ON
    DEBUG_POSTFIX "d"
)
target_compile_features(CyKineCore PUBLIC cxx_std_20)
target_include_directories(CyKineCore
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(CyKineCore PUBLIC CySkalyr::CySkalyr)
cykine_configure_simd(CyKineCore)
cykine_apply_compiler_flags(CyKineCore)
cykine_apply_trace(CyKineCore)
cykine_apply_sanitizer(CyKineCore)
if(NOT MSVC)
    find_package(Threads REQUIRED)
    target_link_libraries(CyKineCore PUBLIC Threads::Threads)
endif()

set(CYKINE_EXPORT_TARGETS CyKineCore)

# ---------------------------------------------------------------------------
# CyKine::Cook — compression, baking, motion database building
# ---------------------------------------------------------------------------
if(CYKINE_BUILD_COOK)
    add_library(CyKineCook STATIC
        src/cook/ClipCompressor.cpp
        src/cook/MotionDbBuilder.cpp
        src/cook/BatVatBaker.cpp
    )
    add_library(CyKine::Cook ALIAS CyKineCook)
    set_target_properties(CyKineCook PROPERTIES
        EXPORT_NAME Cook
        POSITION_INDEPENDENT_CODE ON
        DEBUG_POSTFIX "d"
    )
    target_compile_features(CyKineCook PUBLIC cxx_std_20)
    target_link_libraries(CyKineCook PUBLIC CyKine::Core)
    target_include_directories(CyKineCook PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    cykine_apply_compiler_flags(CyKineCook)
    cykine_apply_trace(CyKineCook)
    cykine_apply_sanitizer(CyKineCook)
    list(APPEND CYKINE_EXPORT_TARGETS CyKineCook)
endif()

# ---------------------------------------------------------------------------
# CyKine::Gltf — optional glTF 2.0 importer (vendored cgltf, MIT)
# ---------------------------------------------------------------------------
if(CYKINE_BUILD_GLTF)
    add_library(CyKineGltf STATIC
        src/io/GltfAnimImporter.cpp
        src/io/CgltfImplementation.cpp
    )
    add_library(CyKine::Gltf ALIAS CyKineGltf)
    set_target_properties(CyKineGltf PROPERTIES
        EXPORT_NAME Gltf
        POSITION_INDEPENDENT_CODE ON
        DEBUG_POSTFIX "d"
    )
    target_compile_features(CyKineGltf PUBLIC cxx_std_20)
    target_link_libraries(CyKineGltf PUBLIC CyKine::Cook)
    target_include_directories(CyKineGltf SYSTEM PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/third_party/cgltf)
    cykine_apply_compiler_flags(CyKineGltf)
    cykine_apply_trace(CyKineGltf)
    cykine_apply_sanitizer(CyKineGltf)
    # Third-party implementation unit: compiled as-is, warnings silenced.
    if(MSVC)
        set_source_files_properties(src/io/CgltfImplementation.cpp PROPERTIES COMPILE_OPTIONS "/W0;/WX-")
    else()
        set_source_files_properties(src/io/CgltfImplementation.cpp PROPERTIES COMPILE_OPTIONS "-w;-Wno-error")
    endif()
    list(APPEND CYKINE_EXPORT_TARGETS CyKineGltf)
endif()

# ---------------------------------------------------------------------------
# CyKine::CyphysBridge — optional IPhysicsRigBridge on Cyphys::Runtime (OFF by default)
# ---------------------------------------------------------------------------
if(CYKINE_ENABLE_CYPHYS)
    find_package(Cyphys CONFIG REQUIRED)
    message(STATUS "CyKine: Cyphys found (${Cyphys_DIR}) - building CyKine::CyphysBridge")
    add_library(CyKineCyphysBridge STATIC src/bridge/CyphysBridge.cpp)
    add_library(CyKine::CyphysBridge ALIAS CyKineCyphysBridge)
    set_target_properties(CyKineCyphysBridge PROPERTIES
        EXPORT_NAME CyphysBridge
        POSITION_INDEPENDENT_CODE ON
        DEBUG_POSTFIX "d"
    )
    target_compile_features(CyKineCyphysBridge PUBLIC cxx_std_20)
    target_link_libraries(CyKineCyphysBridge PUBLIC CyKine::Core Cyphys::Runtime)
    cykine_apply_compiler_flags(CyKineCyphysBridge)
    cykine_apply_trace(CyKineCyphysBridge)
    cykine_apply_sanitizer(CyKineCyphysBridge)
    list(APPEND CYKINE_EXPORT_TARGETS CyKineCyphysBridge)
endif()

# ---------------------------------------------------------------------------
# CyKine::GpuShaders — Slang shaders sharing include/cykine/shared/*.h
# ---------------------------------------------------------------------------
add_library(CyKineGpuShaders INTERFACE)
add_library(CyKine::GpuShaders ALIAS CyKineGpuShaders)
set_target_properties(CyKineGpuShaders PROPERTIES EXPORT_NAME GpuShaders)
target_link_libraries(CyKineGpuShaders INTERFACE CyKine::Core)
set(CyKine_SHADERS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/shaders" CACHE INTERNAL "CyKine Slang shader root (contains cykine/*.slang)")
set(CyKine_SHADER_INCLUDE_DIRS "${CMAKE_CURRENT_SOURCE_DIR}/shaders;${CMAKE_CURRENT_SOURCE_DIR}/include"
    CACHE INTERNAL "Include directories for slangc (-I) when consuming CyKine from source")
set_target_properties(CyKineGpuShaders PROPERTIES CYKINE_SHADERS_DIR "${CyKine_SHADERS_DIR}")
list(APPEND CYKINE_EXPORT_TARGETS CyKineGpuShaders)

# ---------------------------------------------------------------------------
# CyKine::CyKine — umbrella interface target
# ---------------------------------------------------------------------------
add_library(CyKine INTERFACE)
add_library(CyKine::CyKine ALIAS CyKine)
target_link_libraries(CyKine INTERFACE CyKine::Core CyKine::GpuShaders)
if(CYKINE_BUILD_COOK)
    target_link_libraries(CyKine INTERFACE CyKine::Cook)
endif()
list(APPEND CYKINE_EXPORT_TARGETS CyKine)

# ---------------------------------------------------------------------------
# Install & package export
# ---------------------------------------------------------------------------
install(TARGETS ${CYKINE_EXPORT_TARGETS}
    EXPORT CyKineTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
set(_cykine_header_excludes)
if(NOT CYKINE_ENABLE_CYPHYS)
    list(APPEND _cykine_header_excludes PATTERN "bridge" EXCLUDE)
endif()
if(NOT CYKINE_BUILD_GLTF)
    list(APPEND _cykine_header_excludes PATTERN "io" EXCLUDE)
endif()
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR} ${_cykine_header_excludes})
# Shaders + a copy of the shared C++/Slang headers so CyKine_SHADERS_DIR is self-contained.
install(DIRECTORY shaders/cykine DESTINATION ${CMAKE_INSTALL_DATADIR}/CyKine/shaders)
install(DIRECTORY include/cykine/shared DESTINATION ${CMAKE_INSTALL_DATADIR}/CyKine/shaders/cykine)
install(EXPORT CyKineTargets
    NAMESPACE CyKine::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/CyKine
)
set(CYKINE_INSTALL_SHADERS_DIR ${CMAKE_INSTALL_DATADIR}/CyKine/shaders)
configure_package_config_file(
    cmake/CyKineConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/CyKineConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/CyKine
    PATH_VARS CYKINE_INSTALL_SHADERS_DIR
)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/CyKineConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMinorVersion
)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/CyKineConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/CyKineConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/CyKine
)
install(FILES LICENSE third_party/manifest.json DESTINATION ${CMAKE_INSTALL_DATADIR}/CyKine)
install(DIRECTORY third_party/licenses/ DESTINATION ${CMAKE_INSTALL_DATADIR}/CyKine/licenses)
install(DIRECTORY docs/ DESTINATION ${CMAKE_INSTALL_DOCDIR})
install(DIRECTORY Documentation/ DESTINATION ${CMAKE_INSTALL_DOCDIR}/Documentation)

# ---------------------------------------------------------------------------
# Validation tests (opt-in)
# ---------------------------------------------------------------------------
if(CYKINE_BUILD_TESTS)
    enable_testing()

    # The MSVC AddressSanitizer runtime DLL sits next to cl.exe, which is not on the PATH of a
    # plain shell: without it a sanitized test exits with 0xc0000135 (DLL not found).
    function(cykine_sanitizer_test_environment test_name)
        if(CYKINE_SANITIZE_ADDRESS AND MSVC)
            get_filename_component(cykine_msvc_bin "${CMAKE_CXX_COMPILER}" DIRECTORY)
            set_tests_properties(${test_name} PROPERTIES
                ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${cykine_msvc_bin}")
        endif()
    endfunction()

    function(cykine_add_test test_name test_source)
        add_executable(${test_name} ${test_source})
        target_link_libraries(${test_name} PRIVATE CyKine::CyKine ${ARGN})
        target_include_directories(${test_name} PRIVATE src tests)
        cykine_apply_compiler_flags(${test_name})
        cykine_apply_sanitizer(${test_name})
        cykine_copy_runtime_dlls(${test_name})
        add_test(NAME ${test_name} COMMAND ${test_name})
        cykine_sanitizer_test_environment(${test_name})
    endfunction()

    if(CYKINE_TRACE AND CYKINE_BUILD_COOK)
        cykine_add_test(cykine_trace_regression tests/TraceRegression.cpp)
        cykine_apply_trace(cykine_trace_regression)
        target_link_libraries(cykine_trace_regression PRIVATE CyInsightLib::Trace)
        if(CYKINE_BUILD_GLTF)
            target_link_libraries(cykine_trace_regression PRIVATE CyKine::Gltf)
            target_compile_definitions(cykine_trace_regression PRIVATE CYKINE_TRACE_TEST_GLTF=1)
        endif()
        cykine_copy_runtime_dlls(cykine_trace_regression)
    endif()

    # Jalon 0
    cykine_add_test(cykine_contracts tests/Contracts.cpp)
    cykine_add_test(cykine_cyngine_base_link tests/CyngineBaseLink.cpp)
    cykine_add_test(cykine_job_system_stress tests/JobSystemStress.cpp)
    cykine_add_test(cykine_frame_invariance tests/FrameInvarianceRegression.cpp)
    cykine_add_test(cykine_compression_simd_regression tests/CompressionAndSimdRegression.cpp)

    # Jalon 1
    cykine_add_test(cykine_graph_motionmatch_regression tests/GraphAndMotionMatchRegression.cpp)
    # Jalon 2
    cykine_add_test(cykine_ik_retarget_regression tests/IkAndRetargetRegression.cpp)
    # Jalon 3
    cykine_add_test(cykine_physical_animation_regression tests/PhysicalAnimationRegression.cpp)
    # Jalon 4
    cykine_add_test(cykine_unified_tier_batvat_regression tests/UnifiedTierBatVatRegression.cpp)

    # Jalon 5
    if(CYKINE_BUILD_GLTF)
        cykine_add_test(cykine_gltf_import_regression tests/GltfImportRegression.cpp CyKine::Gltf)
    endif()
    if(CYKINE_ENABLE_CYPHYS)
        cykine_add_test(cykine_cyphys_bridge_regression tests/CyphysBridgeRegression.cpp CyKine::CyphysBridge)
    endif()

    # C++20 <-> Slang layout parity (+ shader compilation) when slangc is available.
    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(CYKINE_SLANGC_EXECUTABLE AND Python3_Interpreter_FOUND)
        message(STATUS "CyKine: slangc found (${CYKINE_SLANGC_EXECUTABLE}) - Slang layout test enabled")
        add_test(NAME cykine_slang_layout
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/SlangLayoutCheck.py
                --slangc ${CYKINE_SLANGC_EXECUTABLE}
                --contracts $<TARGET_FILE:cykine_contracts>
                --include ${CMAKE_CURRENT_SOURCE_DIR}/include
                --probe ${CMAKE_CURRENT_SOURCE_DIR}/tests/slang/LayoutProbe.slang
                --shaders ${CMAKE_CURRENT_SOURCE_DIR}/shaders/cykine
                --work ${CMAKE_CURRENT_BINARY_DIR}/slang_check)
        cykine_sanitizer_test_environment(cykine_slang_layout)
    else()
        message(STATUS "CyKine: slangc not found - Slang layout test skipped (set CYKINE_SLANG_DIR)")
    endif()
endif()

# ---------------------------------------------------------------------------
# Measurements (opt-in): 1 000 CPU rigs, 50 000 GPU drivers, zero allocation proof
# ---------------------------------------------------------------------------
if(CYKINE_BUILD_MEASUREMENTS)
    add_executable(cykine_measurements tests/Measurements.cpp)
    target_link_libraries(cykine_measurements PRIVATE CyKine::CyKine)
    target_include_directories(cykine_measurements PRIVATE src tests)
    cykine_apply_compiler_flags(cykine_measurements)
    # Every executable of a sanitized build is sanitized too: MSVC refuses to link an
    # unsanitized object with sanitized libraries (LNK2038 annotate_string / annotate_vector).
    cykine_apply_sanitizer(cykine_measurements)
    cykine_copy_runtime_dlls(cykine_measurements)
    if(CYKINE_BUILD_TESTS AND NOT CYKINE_SANITIZE_ADDRESS)
        add_test(NAME cykine_measurements_quick COMMAND cykine_measurements --quick)
    endif()
endif()

# ---------------------------------------------------------------------------
# Examples (opt-in)
# ---------------------------------------------------------------------------
if(CYKINE_BUILD_EXAMPLES)
    function(cykine_add_example ex_name ex_source)
        add_executable(${ex_name} ${ex_source})
        target_link_libraries(${ex_name} PRIVATE CyKine::CyKine ${ARGN})
        target_include_directories(${ex_name} PRIVATE examples tests)
        cykine_apply_compiler_flags(${ex_name})
        cykine_apply_sanitizer(${ex_name})
        cykine_copy_runtime_dlls(${ex_name})
    endfunction()
    cykine_add_example(cykine_ex_trace examples/TraceCapture.cpp)
    cykine_apply_trace(cykine_ex_trace)
    cykine_copy_runtime_dlls(cykine_ex_trace)
    cykine_add_example(cykine_ex_motion_matching_ik examples/MotionMatchingAndIkDemo.cpp)
    if(CYKINE_ENABLE_CYPHYS)
        cykine_add_example(cykine_ex_physical_balance examples/PhysicalAnimationBalanceDemo.cpp CyKine::CyphysBridge)
        target_compile_definitions(cykine_ex_physical_balance PRIVATE CYKINE_EXAMPLE_WITH_CYPHYS=1)
    else()
        cykine_add_example(cykine_ex_physical_balance examples/PhysicalAnimationBalanceDemo.cpp)
        target_compile_definitions(cykine_ex_physical_balance PRIVATE CYKINE_EXAMPLE_WITH_CYPHYS=0)
    endif()
    cykine_add_example(cykine_ex_unified_tiers examples/UnifiedTierPromotionBatVat.cpp)
    cykine_add_example(cykine_ex_retarget_facial examples/RetargetingAndFacialDemo.cpp)
endif()
