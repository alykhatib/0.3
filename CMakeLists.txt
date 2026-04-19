cmake_minimum_required(VERSION 3.24)
project(ArcadeRacerGlue LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ============================================================
#  External dependencies
# ============================================================
find_package(Vulkan REQUIRED)

# SDL3
find_package(SDL3 QUIET)
if (NOT SDL3_FOUND)
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(SDL3 REQUIRED sdl3)
endif()

# VMA – header-only, shipped with the Vulkan SDK
find_path(VMA_INCLUDE_DIR vk_mem_alloc.h
    HINTS
        $ENV{VULKAN_SDK}/Include
        $ENV{VULKAN_SDK}/include
        /usr/local/include
        /usr/include
)
if(NOT VMA_INCLUDE_DIR)
    set(VMA_INCLUDE_DIR "$ENV{VULKAN_SDK}/Include")
endif()
message(STATUS "VMA include: ${VMA_INCLUDE_DIR}")

# ============================================================
#  Jolt Physics  (fetched automatically)
# ============================================================
set(CMAKE_POLICY_DEFAULT_CMP0177 NEW)

# Force Jolt to use /MD (Dynamic) instead of /MT (Static) to match Vulkan/SDL
set(USE_STATIC_MSVC_RUNTIME_LIBRARY OFF CACHE BOOL "Use dynamic MSVC runtime" FORCE)

include(FetchContent)

FetchContent_Declare(JoltPhysics
    GIT_REPOSITORY https://github.com/jrouwe/JoltPhysics.git
    GIT_TAG        v5.5.0
    SOURCE_SUBDIR  Build)

FetchContent_MakeAvailable(JoltPhysics)

# ---------------------------------------------------------------
# Fix: Jolt v5.1.0 + Windows SDK 10.0.26100 incompatibility.
# Jolt enables /Zc:enumTypes which triggers C4865 in wingdi.h and
# winuser.h. Jolt's own /WX then promotes those to hard errors.
# Patch the Jolt target directly so only Jolt is affected.
# ---------------------------------------------------------------
if(TARGET Jolt)
    target_compile_options(Jolt PRIVATE
        /FIJolt/Jolt.h
        /wd4865     # enum underlying-type change warning
        /WX-        # don't treat warnings as errors inside Jolt
    )
endif()

# ============================================================
#  ArcadeRacerGlue  – static library
# ============================================================
add_library(ArcadeRacerGlue STATIC
    src/renderer/MeshBuffer.cpp     # contains VMA_IMPLEMENTATION
    src/renderer/VulkanRenderer.cpp   
    #src/renderer/GpuUploader.cpp      
    src/physics/VehicleController.cpp 
    src/physics/JoltIntegration.cpp   
    src/input/InputManager.cpp
    src/camera/Camera.cpp
    src/core/GameLoop.cpp
    # src/physics/JoltDebugRenderer.cpp   # uncomment when ready
)

# Pull the Jolt include root from the Jolt target itself.
# This gives us the path that contains the Jolt/ subfolder,
# e.g. build/_deps/joltphysics-src — no hard-coded paths needed.
get_target_property(_JOLT_INCDIRS Jolt INTERFACE_INCLUDE_DIRECTORIES)
list(GET _JOLT_INCDIRS 0 _JOLT_ROOT)

target_include_directories(ArcadeRacerGlue PUBLIC
    include
    ${_JOLT_ROOT}           # exposes Jolt/Jolt.h, Jolt/Physics/… etc.
    ${VMA_INCLUDE_DIR}
    ${Vulkan_INCLUDE_DIRS}
    ${SDL3_INCLUDE_DIRS}
)

# Keep all Jolt compile definitions in sync between the Jolt static library
# and any target that includes Jolt headers in this project.
target_compile_definitions(ArcadeRacerGlue PUBLIC
    $<TARGET_PROPERTY:Jolt,COMPILE_DEFINITIONS>
    $<TARGET_PROPERTY:Jolt,INTERFACE_COMPILE_DEFINITIONS>
)

target_compile_definitions(ArcadeRacerGlue PUBLIC
    NOMINMAX                    # stop Windows.h clobbering std::min/max
    WIN32_LEAN_AND_MEAN         # trim Windows.h to reduce header noise
)

# /FIJolt/Jolt.h  — no spaces, no extra quotes around the token.
# CMake on Windows will otherwise embed literal quote chars in the
# flag string, producing the broken  /FI"Jolt/Jolt.h"  that MSVC
# cannot resolve.  The bare /FI<filename> form works correctly.
# The Jolt include root is already on the include path, so the
# compiler can find  Jolt/Jolt.h  via the normal search.
target_compile_options(ArcadeRacerGlue PUBLIC
    /wd4865             # Windows SDK enum-type warning
    /wd4244             # float/double conversion warnings from Jolt
)

target_link_libraries(ArcadeRacerGlue PRIVATE
    Vulkan::Vulkan
    ${SDL3_LIBRARIES}
    Jolt
)

# ============================================================
#  ArcadeRacerGlueTest  – the runnable executable
#
#  There is no separate ArcadeRacerEngine target in this project.
#  All engine code is compiled into ArcadeRacerGlue above.
# ============================================================
add_executable(ArcadeRacerGlueTest src/main.cpp)
target_link_libraries(ArcadeRacerGlueTest PRIVATE
    ArcadeRacerGlue
)

# ============================================================
#  Shader compilation
# ============================================================
find_program(GLSLC glslc
    HINTS $ENV{VULKAN_SDK}/Bin $ENV{VULKAN_SDK}/bin
    PATH_SUFFIXES bin)

if(GLSLC)
    set(SHADER_SRC ${CMAKE_SOURCE_DIR}/src/shaders)
    set(SHADER_OUT ${CMAKE_BINARY_DIR}/shaders)
    file(MAKE_DIRECTORY ${SHADER_OUT})

    foreach(SHADER forward.vert forward.frag line.vert line.frag)
        add_custom_command(
            OUTPUT  ${SHADER_OUT}/${SHADER}.spv
            COMMAND ${GLSLC} ${SHADER_SRC}/${SHADER} -o ${SHADER_OUT}/${SHADER}.spv
            DEPENDS ${SHADER_SRC}/${SHADER}
            COMMENT "Compiling shader: ${SHADER}"
            VERBATIM)
        list(APPEND SPV_FILES ${SHADER_OUT}/${SHADER}.spv)
    endforeach()

    add_custom_target(GlueShaders ALL DEPENDS ${SPV_FILES})
    add_dependencies(ArcadeRacerGlueTest GlueShaders)
else()
    message(WARNING
        "glslc not found – shaders will not be compiled. "
        "Add the Vulkan SDK Bin directory to your PATH.")
endif()