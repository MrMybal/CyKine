# Out-of-tree consumer of an installed CyKine package (validates the CMake export).
cmake_minimum_required(VERSION 3.24)
project(CyKineConsumer LANGUAGES CXX)

find_package(CyKine CONFIG REQUIRED)

add_executable(cykine_consumer main.cpp)
target_link_libraries(cykine_consumer PRIVATE CyKine::CyKine)
target_compile_features(cykine_consumer PRIVATE cxx_std_20)
target_compile_definitions(cykine_consumer PRIVATE CYKINE_SHADERS_DIR_STR="${CyKine_SHADERS_DIR}")

if(NOT EXISTS "${CyKine_SHADERS_DIR}/cykine/CyKineBatEval.slang")
    message(FATAL_ERROR "CyKine_SHADERS_DIR does not contain cykine/CyKineBatEval.slang")
endif()
if(NOT EXISTS "${CyKine_SHADERS_DIR}/cykine/shared/GpuAnimDriver.h")
    message(FATAL_ERROR "CyKine_SHADERS_DIR does not ship the shared C++/Slang headers")
endif()
get_target_property(_cyk_shader_dir CyKine::GpuShaders CYKINE_SHADERS_DIR)
message(STATUS "CyKine ${CyKine_VERSION}: shaders at ${CyKine_SHADERS_DIR} (GpuShaders property: ${_cyk_shader_dir})")
