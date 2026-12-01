# CyKine SIMD per-source-file configuration.
# Never uses a global -march=native; each ISA lives in src/simd/<Isa>.cpp with
# its own flags and is selected at runtime (src/core/Cpu.cpp).

include(CheckCXXCompilerFlag)

function(cykine_configure_simd target_name)
    if(MSVC AND CMAKE_CXX_COMPILER_ARCHITECTURE_ID)
        string(TOLOWER "${CMAKE_CXX_COMPILER_ARCHITECTURE_ID}" cyk_processor)
    else()
        string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" cyk_processor)
    endif()

    set(cyk_sse2 0)
    set(cyk_avx2 0)
    set(cyk_avx512 0)
    set(cyk_neon 0)
    set(cyk_sve 0)

    target_sources(${target_name} PRIVATE
        ${PROJECT_SOURCE_DIR}/src/simd/Scalar.cpp
        ${PROJECT_SOURCE_DIR}/src/simd/SimdDispatch.cpp
    )

    if(CYKINE_ENABLE_SIMD)
        if(cyk_processor MATCHES "^(amd64|x86_64|x64|x86|i[3-6]86)$")
            set(cyk_sse2 1)
            set(cyk_avx2 1)
            target_sources(${target_name} PRIVATE
                ${PROJECT_SOURCE_DIR}/src/simd/Sse2.cpp
                ${PROJECT_SOURCE_DIR}/src/simd/Avx2.cpp
            )
            if(MSVC)
                set_source_files_properties(${PROJECT_SOURCE_DIR}/src/simd/Avx2.cpp PROPERTIES COMPILE_OPTIONS "/arch:AVX2")
                if(CMAKE_SIZEOF_VOID_P EQUAL 4)
                    set_source_files_properties(${PROJECT_SOURCE_DIR}/src/simd/Sse2.cpp PROPERTIES COMPILE_OPTIONS "/arch:SSE2")
                endif()
            else()
                set_source_files_properties(${PROJECT_SOURCE_DIR}/src/simd/Sse2.cpp PROPERTIES COMPILE_OPTIONS "-msse2")
                set_source_files_properties(${PROJECT_SOURCE_DIR}/src/simd/Avx2.cpp PROPERTIES COMPILE_OPTIONS "-mavx2")
            endif()
            if(CYKINE_ENABLE_AVX512 AND CMAKE_SIZEOF_VOID_P EQUAL 8)
                set(cyk_avx512 1)
                target_sources(${target_name} PRIVATE ${PROJECT_SOURCE_DIR}/src/simd/Avx512.cpp)
                if(MSVC)
                    set_source_files_properties(${PROJECT_SOURCE_DIR}/src/simd/Avx512.cpp PROPERTIES COMPILE_OPTIONS "/arch:AVX512")
                else()
                    set_source_files_properties(${PROJECT_SOURCE_DIR}/src/simd/Avx512.cpp PROPERTIES COMPILE_OPTIONS "-mavx512f")
                endif()
            endif()
        elseif(cyk_processor MATCHES "^(arm64|aarch64)$")
            set(cyk_neon 1)
            target_sources(${target_name} PRIVATE ${PROJECT_SOURCE_DIR}/src/simd/Neon.cpp)
            if(CYKINE_ENABLE_SVE AND NOT MSVC)
                check_cxx_compiler_flag("-march=armv8.2-a+sve" CYKINE_COMPILER_HAS_SVE)
                if(CYKINE_COMPILER_HAS_SVE)
                    set(cyk_sve 1)
                    target_sources(${target_name} PRIVATE ${PROJECT_SOURCE_DIR}/src/simd/Sve.cpp)
                    set_source_files_properties(${PROJECT_SOURCE_DIR}/src/simd/Sve.cpp PROPERTIES COMPILE_OPTIONS "-march=armv8.2-a+sve")
                endif()
            endif()
        endif()
    endif()

    target_compile_definitions(${target_name} PUBLIC
        CYKINE_HAS_SSE2=${cyk_sse2}
        CYKINE_HAS_AVX2=${cyk_avx2}
        CYKINE_HAS_AVX512=${cyk_avx512}
        CYKINE_HAS_NEON=${cyk_neon}
        CYKINE_HAS_SVE=${cyk_sve}
    )

    set(CYKINE_COMPILED_SSE2 ${cyk_sse2} PARENT_SCOPE)
    set(CYKINE_COMPILED_AVX2 ${cyk_avx2} PARENT_SCOPE)
    set(CYKINE_COMPILED_AVX512 ${cyk_avx512} PARENT_SCOPE)
    set(CYKINE_COMPILED_NEON ${cyk_neon} PARENT_SCOPE)
    set(CYKINE_COMPILED_SVE ${cyk_sve} PARENT_SCOPE)
endfunction()
