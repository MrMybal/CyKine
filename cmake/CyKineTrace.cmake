# The application owns the session; CyKine only emits into its shared runtime.
# Ordinary builds neither resolve nor download CyInsightLib.
if(NOT CYKINE_TRACE)
    return()
endif()

if(NOT TARGET CyInsightLib::CyInsightLib)
    find_package(CyInsightLib 0.1.1 CONFIG QUIET)
endif()
if(NOT TARGET CyInsightLib::CyInsightLib)
    if(NOT CYKINE_TRACE_FETCH)
        message(FATAL_ERROR "CYKINE_TRACE requires CyInsightLib::CyInsightLib. Set CMAKE_PREFIX_PATH or enable CYKINE_TRACE_FETCH.")
    endif()
    include(FetchContent)
    FetchContent_Declare(CyInsightLib
        GIT_REPOSITORY https://github.com/MrMybal/CyInsightLib.git
        GIT_TAG bc844721f2c1be0d037cc506be4f7d0d921329a4 # v0.1.1
        GIT_SUBMODULES "")
    function(cykine_provide_trace_runtime)
        set(BUILD_SHARED_LIBS ON)
        set(CYINSIGHTLIB_ENABLED ON)
        set(CYINSIGHTLIB_BUILD_TESTS OFF)
        set(CYINSIGHTLIB_BUILD_EXAMPLE OFF)
        set(CYINSIGHTLIB_BUILD_BENCHMARK OFF)
        # Standalone CyKine installs must remain consumable through find_package.
        set(CYINSIGHTLIB_INSTALL ON)
        FetchContent_MakeAvailable(CyInsightLib)
    endfunction()
    cykine_provide_trace_runtime()
endif()

get_target_property(_cykine_trace_type CyInsightLib::CyInsightLib TYPE)
if(NOT _cykine_trace_type STREQUAL "SHARED_LIBRARY")
    message(FATAL_ERROR "CYKINE_TRACE requires one shared CyInsightLib runtime. Build it with BUILD_SHARED_LIBS=ON so the host and its modules share a session.")
endif()
