cmake_minimum_required(VERSION 3.20)
project(fsx_clean_room LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(FSX_BUILD_32BIT "Build 32-bit PE32 binaries (requires 32-bit multilib or i686-w64-mingw32 libs)" OFF)

if(FSX_BUILD_32BIT AND MINGW)
    add_compile_options(-m32)
    add_link_options(-m32)
endif()

if(MSVC)
    add_compile_options(/W4)
else()
    add_compile_options(-Wall -Wextra)
endif()

# Place all DLLs and test executables together so LoadLibrary finds shims
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")

# 1. Ordinal-compatible DLL shims
add_library(util SHARED
    shims/util_shim.cpp
    shims/util_shim.def
)
set_target_properties(util PROPERTIES PREFIX "" OUTPUT_NAME "util")

add_library(API SHARED
    shims/api_shim.cpp
    shims/api_shim.def
)
set_target_properties(API PROPERTIES PREFIX "" OUTPUT_NAME "API")

add_library(simscheduler SHARED
    shims/simscheduler_shim.cpp
    shims/simscheduler_shim.def
)
set_target_properties(simscheduler PROPERTIES PREFIX "" OUTPUT_NAME "simscheduler")

add_library(g2d SHARED
    shims/g2d_shim.cpp
    shims/g2d_shim.def
)
set_target_properties(g2d PROPERTIES PREFIX "" OUTPUT_NAME "g2d")
target_link_libraries(g2d PRIVATE d3d11 dxgi d3dcompiler)

add_library(g3d SHARED
    shims/g3d_shim.cpp
    shims/g3d_shim.def
)
set_target_properties(g3d PROPERTIES PREFIX "" OUTPUT_NAME "g3d")
target_link_libraries(g3d PRIVATE d3d11 d3dcompiler)

add_library(terrain SHARED
    shims/terrain_shim.cpp
    shims/terrain_shim.def
)
set_target_properties(terrain PROPERTIES PREFIX "" OUTPUT_NAME "terrain")

set(BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(BUILD_PYTHON_MODULE OFF CACHE BOOL "" FORCE)
set(BUILD_JULIA_PACKAGE OFF CACHE BOOL "" FORCE)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
add_subdirectory(third_party/jsbsim EXCLUDE_FROM_ALL)

add_library(sim1 SHARED
    shims/sim1_shim.cpp
    shims/sim1_shim.def
)
set_target_properties(sim1 PROPERTIES PREFIX "" OUTPUT_NAME "sim1")
target_link_libraries(sim1 PRIVATE libJSBSim)
target_compile_definitions(sim1 PRIVATE FSX_JSBSIM_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/third_party/jsbsim")

add_library(weather SHARED
    shims/weather_shim.cpp
    shims/weather_shim.def
)
set_target_properties(weather PROPERTIES PREFIX "" OUTPUT_NAME "weather")

add_library(sound SHARED
    shims/sound_shim.cpp
    shims/sound_shim.def
)
set_target_properties(sound PROPERTIES PREFIX "" OUTPUT_NAME "sound")
target_link_libraries(sound PRIVATE winmm)

add_library(simprop SHARED
    shims/simprop_shim.cpp
    shims/simprop_shim.def
)
set_target_properties(simprop PROPERTIES PREFIX "" OUTPUT_NAME "simprop")
target_link_libraries(simprop PRIVATE ole32)

set(P3D_SDK_ROOT "C:/Program Files (x86)/Lockheed Martin/Prepar3D SDK 1.4.4747.0" CACHE PATH "Path to Prepar3D 1.4 / FSX-compatible SDK")
set(P3D_GAUGES_INC "${P3D_SDK_ROOT}/SimObject Creation Kit/Panels and Gauges SDK/inc")
if(EXISTS "${P3D_GAUGES_INC}/gauges.h")
    add_library(panels SHARED
        shims/panels_shim.cpp
        shims/panels_shim.def
    )
    set_target_properties(panels PROPERTIES PREFIX "" OUTPUT_NAME "panels")
    target_include_directories(panels PRIVATE "${P3D_GAUGES_INC}")
endif()

# 2. Clean-room host stub executable
add_executable(fsx_host_stub WIN32
    fsx_host_stub.cpp
)
add_dependencies(fsx_host_stub API simscheduler g2d g3d terrain sim1 weather sound)
target_link_libraries(fsx_host_stub PRIVATE ws2_32)
if(TARGET panels)
    add_dependencies(fsx_host_stub panels)
endif()

add_executable(fsx_aircraft_converter
    tools/fsx_aircraft_converter.cpp
)
target_link_libraries(fsx_aircraft_converter PRIVATE urlmon)

# 3. Verification & unit tests
enable_testing()

add_executable(util_geodesy_test
    util_geodesy_test.cpp
)
add_test(NAME util_geodesy_test COMMAND util_geodesy_test)

add_executable(shim_verification_test
    tests/shim_verification_test.cpp
)
add_dependencies(shim_verification_test util API simscheduler)
add_test(NAME shim_verification_test COMMAND shim_verification_test)

add_executable(g2d_simprop_test
    tests/g2d_simprop_test.cpp
)
add_dependencies(g2d_simprop_test g2d simprop)
add_test(NAME g2d_simprop_test COMMAND g2d_simprop_test)

add_test(NAME headless_tick_loop_test COMMAND fsx_host_stub --headless-ticks=10)
add_test(NAME d3d11_render_loop_test COMMAND fsx_host_stub --d3d11-frames=5)
add_test(NAME vertical_slice_test COMMAND fsx_host_stub --vertical-slice=10)

add_executable(world_sim_test
    tests/world_sim_test.cpp
)
add_dependencies(world_sim_test terrain sim1 weather sound)
        target_link_libraries(world_sim_test PRIVATE ws2_32)
add_test(NAME world_sim_test COMMAND world_sim_test)

if(TARGET panels)
    add_executable(panels_gauge_test
        tests/panels_gauge_test.cpp
    )
    target_include_directories(panels_gauge_test PRIVATE "${P3D_GAUGES_INC}")
    add_dependencies(panels_gauge_test panels)
    add_test(NAME panels_gauge_test COMMAND panels_gauge_test)
endif()

set(P3D_SIMCONNECT_INC "${P3D_SDK_ROOT}/Core Utilities Kit/SimConnect SDK/Inc")
set(P3D_SIMCONNECT_LIB "${P3D_SDK_ROOT}/Core Utilities Kit/SimConnect SDK/lib/SimConnect.lib")
if(EXISTS "${P3D_SIMCONNECT_INC}/SimConnect.h")
    if(MSVC AND CMAKE_SIZEOF_VOID_P EQUAL 4 AND EXISTS "${P3D_SIMCONNECT_LIB}")
        add_executable(simconnect_client_test
            tests/simconnect_client_test.cpp
        )
        set_property(TARGET simconnect_client_test PROPERTY MSVC_RUNTIME_LIBRARY "MultiThreadedDLL")
        target_include_directories(simconnect_client_test PRIVATE "${P3D_SIMCONNECT_INC}")
        target_link_libraries(simconnect_client_test PRIVATE "${P3D_SIMCONNECT_LIB}" ws2_32 legacy_stdio_definitions)
        add_test(NAME simconnect_client_test COMMAND simconnect_client_test)
    elseif(CMAKE_SIZEOF_VOID_P EQUAL 8)
        add_library(simconnect STATIC
            shims/simconnect_shim.cpp
        )
        target_include_directories(simconnect PUBLIC "${P3D_SIMCONNECT_INC}")
        add_executable(simconnect_client_test
            tests/simconnect_client_test.cpp
        )
        target_link_libraries(simconnect_client_test PRIVATE simconnect ws2_32)
        add_test(NAME simconnect_client_test COMMAND simconnect_client_test)
    endif()
endif()
