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
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/third_party/streamline/include/sl.h")
    target_include_directories(g2d PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/third_party/streamline/include")
    target_compile_definitions(g2d PRIVATE OPENFSX_HAS_STREAMLINE=1)
endif()
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/third_party/hbaoplus/include/GFSDK_SSAO.h")
    target_include_directories(g2d PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/third_party/hbaoplus/include")
    target_compile_definitions(g2d PRIVATE OPENFSX_HAS_HBAOPLUS=1)
endif()

add_library(g3d SHARED
    shims/g3d_shim.cpp
    shims/g3d_shim.def
)
set_target_properties(g3d PROPERTIES PREFIX "" OUTPUT_NAME "g3d")
target_link_libraries(g3d PRIVATE d3d11 d3dcompiler gdi32)

add_library(terrain SHARED
    shims/terrain_shim.cpp
    shims/terrain_shim.def
)
set_target_properties(terrain PROPERTIES PREFIX "" OUTPUT_NAME "terrain")

set(BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(BUILD_PYTHON_MODULE OFF CACHE BOOL "" FORCE)
set(BUILD_JULIA_PACKAGE OFF CACHE BOOL "" FORCE)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
# Skip JSBSim CPack/packaging (open-fsx only builds libJSBSim, and upstream
# third_party/jsbsim/.gitignore excludes COPYING so fresh clones lack it).
set(SKBUILD ON)
add_subdirectory(third_party/jsbsim EXCLUDE_FROM_ALL)
unset(SKBUILD)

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
target_link_libraries(weather PRIVATE wininet)

add_library(sound SHARED
    shims/sound_shim.cpp
    shims/sound_shim.def
)
set_target_properties(sound PROPERTIES PREFIX "" OUTPUT_NAME "sound")
target_link_libraries(sound PRIVATE winmm ole32)

add_library(simprop SHARED
    shims/simprop_shim.cpp
    shims/simprop_shim.def
)
set_target_properties(simprop PROPERTIES PREFIX "" OUTPUT_NAME "simprop")
target_link_libraries(simprop PRIVATE ole32)

add_library(livingwater SHARED
    shims/livingwater_shim.cpp
    shims/livingwater_shim.def
)
set_target_properties(livingwater PROPERTIES PREFIX "" OUTPUT_NAME "livingwater")

add_library(visualfx SHARED
    shims/visualfx_shim.cpp
    shims/visualfx_shim.def
)
set_target_properties(visualfx PROPERTIES PREFIX "" OUTPUT_NAME "visualfx")

# ---------------------------------------------------------------------------
# Optional FSX-compatible SDK (Prepar3D 1.4 SDK, or the FSX SDK shipped inside
# the game install). Either one supplies gauges.h for panels.dll and
# SimConnect.h for the clean-room x64 client. An explicit -DP3D_SDK_ROOT wins;
# otherwise common install locations are probed so the project builds on any
# machine without hand-editing paths.
# ---------------------------------------------------------------------------
set(P3D_SDK_ROOT "" CACHE PATH "Path to Prepar3D 1.4 / FSX-compatible SDK")
set(FSX_INSTALL_ROOT "" CACHE PATH "FSX installation root used by data-driven tests")

function(fsx_sdk_is_valid _dir _out)
    if(EXISTS "${_dir}/SimObject Creation Kit/Panels and Gauges SDK/inc/gauges.h")
        set(${_out} TRUE PARENT_SCOPE)
    else()
        set(${_out} FALSE PARENT_SCOPE)
    endif()
endfunction()

set(_fsx_sdk_candidates "")
set(_steam_libraries "")
foreach(_vdf "C:/Program Files (x86)/Steam/steamapps/libraryfolders.vdf")
    if(EXISTS "${_vdf}")
        file(STRINGS "${_vdf}" _lib_lines REGEX "\"path\"")
        foreach(_line IN LISTS _lib_lines)
            string(REGEX REPLACE "^.*\"path\"[ \t]+\"([^\"]+)\".*$" "\\1" _lib "${_line}")
            string(REPLACE "\\\\" "/" _lib "${_lib}")
            list(APPEND _steam_libraries "${_lib}")
        endforeach()
    endif()
endforeach()

if(DEFINED ENV{FSX_SDK_ROOT})
    list(APPEND _fsx_sdk_candidates "$ENV{FSX_SDK_ROOT}")
endif()
if(DEFINED ENV{FSX_ROOT})
    list(APPEND _fsx_sdk_candidates "$ENV{FSX_ROOT}/SDK")
endif()

set(FSX_SDK_SEARCH_DRIVES "C;D;E;F;G;H" CACHE STRING
    "Drive letters probed for Prepar3D SDK / FSX installations")
foreach(_drive IN LISTS FSX_SDK_SEARCH_DRIVES)
    file(GLOB _p3d_dirs
         "${_drive}:/Program Files (x86)/Lockheed Martin/Prepar3D SDK *"
         "${_drive}:/Program Files/Lockheed Martin/Prepar3D SDK *")
    list(APPEND _fsx_sdk_candidates ${_p3d_dirs})
endforeach()

list(APPEND _fsx_sdk_candidates
    "C:/Program Files (x86)/Microsoft Games/Microsoft Flight Simulator X/SDK"
    "C:/Program Files (x86)/Steam/steamapps/common/FSX/SDK"
)
foreach(_lib IN LISTS _steam_libraries)
    list(APPEND _fsx_sdk_candidates "${_lib}/steamapps/common/FSX/SDK")
endforeach()
list(REMOVE_DUPLICATES _fsx_sdk_candidates)

foreach(_cand IN LISTS _fsx_sdk_candidates)
    fsx_sdk_is_valid("${_cand}" _cand_valid)
    if(_cand_valid AND NOT P3D_SDK_ROOT)
        set(P3D_SDK_ROOT "${_cand}" CACHE PATH "Path to Prepar3D 1.4 / FSX-compatible SDK" FORCE)
        message(STATUS "FSX-compatible SDK: ${P3D_SDK_ROOT}")
    endif()
endforeach()

# Detect the FSX game install independently of the SDK.
function(fsx_root_is_valid _dir _out)
    if(EXISTS "${_dir}/Scenery" AND EXISTS "${_dir}/SimObjects")
        set(${_out} TRUE PARENT_SCOPE)
    else()
        set(${_out} FALSE PARENT_SCOPE)
    endif()
endfunction()

set(_fsx_root_candidates "")
if(DEFINED ENV{FSX_ROOT})
    list(APPEND _fsx_root_candidates "$ENV{FSX_ROOT}")
endif()
if(DEFINED ENV{FSX_SDK_ROOT})
    get_filename_component(_env_root "$ENV{FSX_SDK_ROOT}" DIRECTORY)
    list(APPEND _fsx_root_candidates "${_env_root}")
endif()
list(APPEND _fsx_root_candidates
    "C:/Program Files (x86)/Microsoft Games/Microsoft Flight Simulator X"
    "C:/Program Files (x86)/Steam/steamapps/common/FSX"
)
foreach(_lib IN LISTS _steam_libraries)
    list(APPEND _fsx_root_candidates "${_lib}/steamapps/common/FSX")
endforeach()
foreach(_drive IN LISTS FSX_SDK_SEARCH_DRIVES)
    list(APPEND _fsx_root_candidates
         "${_drive}:/SteamLibrary/steamapps/common/FSX"
         "${_drive}:/Steam/steamapps/common/FSX")
endforeach()
list(REMOVE_DUPLICATES _fsx_root_candidates)

foreach(_cand IN LISTS _fsx_root_candidates)
    fsx_root_is_valid("${_cand}" _root_valid)
    if(_root_valid AND NOT FSX_INSTALL_ROOT)
        set(FSX_INSTALL_ROOT "${_cand}" CACHE PATH "FSX installation root used by data-driven tests" FORCE)
        message(STATUS "FSX installation root: ${FSX_INSTALL_ROOT}")
    endif()
endforeach()

set(P3D_GAUGES_INC "${P3D_SDK_ROOT}/SimObject Creation Kit/Panels and Gauges SDK/inc")
if(EXISTS "${P3D_GAUGES_INC}/gauges.h")
    add_library(panels SHARED
        shims/panels_shim.cpp
        shims/panels_shim.def
    )
    set_target_properties(panels PROPERTIES PREFIX "" OUTPUT_NAME "panels")
    target_include_directories(panels PRIVATE "${P3D_GAUGES_INC}")
else()
    message(STATUS "No FSX-compatible SDK found: panels.dll and its tests are skipped "
                   "(pass -DP3D_SDK_ROOT=<path containing 'SimObject Creation Kit'>)")
endif()

# 2. Clean-room host stub executable
add_executable(fsx_host_stub WIN32
    fsx_host_stub.cpp
    fsx_addons.cpp
    fsx_gauge_bridge.cpp
    fsx_gauge_render.cpp
)
add_dependencies(fsx_host_stub API simscheduler g2d g3d terrain sim1 weather sound livingwater visualfx)
target_link_libraries(fsx_host_stub PRIVATE ws2_32 comctl32)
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
# Reads the composited frame back and asserts sky/terrain contrast and content,
# so a renderer that silently draws nothing cannot pass.
add_test(NAME render_output_test COMMAND fsx_host_stub --verify-render=8)
add_test(NAME vertical_slice_test COMMAND fsx_host_stub --vertical-slice=10)

add_executable(world_sim_test
    tests/world_sim_test.cpp
)
add_dependencies(world_sim_test terrain sim1 weather sound)
        target_link_libraries(world_sim_test PRIVATE ws2_32)
add_test(NAME world_sim_test COMMAND world_sim_test)
if(FSX_INSTALL_ROOT)
    set_tests_properties(world_sim_test PROPERTIES ENVIRONMENT "FSX_ROOT=${FSX_INSTALL_ROOT}")
endif()

add_library(addon_probe SHARED tests/addon_probe.cpp)
set_target_properties(addon_probe PROPERTIES PREFIX "" OUTPUT_NAME "addon_probe")

add_executable(addons_test
    tests/addons_test.cpp
    fsx_addons.cpp
)
target_compile_definitions(addons_test PRIVATE
    ADDON_DLL_XML_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/dll.xml")
add_dependencies(addons_test addon_probe)
if(TARGET gauge_host32)
    add_dependencies(addons_test gauge_host32)
endif()
add_test(NAME addons_test COMMAND addons_test)

add_executable(livingwater_test
    tests/livingwater_test.cpp
)
add_dependencies(livingwater_test livingwater)
add_test(NAME livingwater_test COMMAND livingwater_test)

add_executable(visualfx_test
    tests/visualfx_test.cpp
)
add_dependencies(visualfx_test visualfx)
add_test(NAME visualfx_test COMMAND visualfx_test)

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
    # Prepar3D 1.4 declares SimConnect_InsertString with BYTE*/BYTE**, while
    # the FSX SDK uses char*/void**. Detect the header style automatically.
    file(STRINGS "${P3D_SIMCONNECT_INC}/SimConnect.h" _insertstring_byte_decl
         REGEX "SimConnect_InsertString *\\( *BYTE")
    if(_insertstring_byte_decl)
        set(FSX_SIMCONNECT_INSERTSTRING_BYTE ON)
        message(STATUS "SimConnect_InsertString uses BYTE* (Prepar3D-style header)")
    else()
        set(FSX_SIMCONNECT_INSERTSTRING_BYTE OFF)
        message(STATUS "SimConnect_InsertString uses char*/void** (FSX-style header)")
    endif()

    if(MSVC AND CMAKE_SIZEOF_VOID_P EQUAL 4 AND EXISTS "${P3D_SIMCONNECT_LIB}")
        add_executable(simconnect_client_test
            tests/simconnect_client_test.cpp
        )
        set_property(TARGET simconnect_client_test PROPERTY MSVC_RUNTIME_LIBRARY "MultiThreadedDLL")
        target_include_directories(simconnect_client_test PRIVATE "${P3D_SIMCONNECT_INC}")
        target_link_libraries(simconnect_client_test PRIVATE "${P3D_SIMCONNECT_LIB}" ws2_32 legacy_stdio_definitions)
        if(FSX_SIMCONNECT_INSERTSTRING_BYTE)
            target_compile_definitions(simconnect_client_test PRIVATE FSX_SIMCONNECT_INSERTSTRING_BYTE=1)
        endif()
        add_test(NAME simconnect_client_test COMMAND simconnect_client_test)
    elseif(CMAKE_SIZEOF_VOID_P EQUAL 8)
        add_library(simconnect STATIC
            shims/simconnect_shim.cpp
        )
        target_include_directories(simconnect PUBLIC "${P3D_SIMCONNECT_INC}")
        if(FSX_SIMCONNECT_INSERTSTRING_BYTE)
            target_compile_definitions(simconnect PUBLIC FSX_SIMCONNECT_INSERTSTRING_BYTE=1)
        endif()
        add_executable(simconnect_client_test
            tests/simconnect_client_test.cpp
        )
        target_link_libraries(simconnect_client_test PRIVATE simconnect ws2_32)
        add_test(NAME simconnect_client_test COMMAND simconnect_client_test)
    endif()
endif()

# ---------------------------------------------------------------------------
# 32-bit legacy gauge surrogate (x64 host cannot load PE32 .gau images).
# Always builds gauge32_probe.dll when vcvars32.bat is available; builds
# gauge_host32.exe and legacy_gauge.dll when gauges.h is also present.
# ---------------------------------------------------------------------------
if(MSVC AND CMAKE_SIZEOF_VOID_P EQUAL 8)
    find_program(VSWHERE_EXE vswhere
        HINTS "C:/Program Files (x86)/Microsoft Visual Studio/Installer")
    set(VCVARS32_CMD "")
    if(VSWHERE_EXE)
        execute_process(
            COMMAND "${VSWHERE_EXE}" -latest -products * -property installationPath
            OUTPUT_VARIABLE _vs_install_path
            OUTPUT_STRIP_TRAILING_WHITESPACE)
        if(_vs_install_path AND EXISTS "${_vs_install_path}/VC/Auxiliary/Build/vcvars32.bat")
            set(VCVARS32_CMD "call \"${_vs_install_path}/VC/Auxiliary/Build/vcvars32.bat\" >nul")
        elseif(_vs_install_path AND EXISTS "${_vs_install_path}/Common7/Tools/VsDevCmd.bat")
            set(VCVARS32_CMD "call \"${_vs_install_path}/Common7/Tools/VsDevCmd.bat\" -no_logo -arch=x86 -host_arch=amd64 >nul")
        endif()
    endif()
    if(NOT VCVARS32_CMD AND EXISTS "C:/Program Files (x86)/Microsoft Visual Studio/2022/BuildTools/VC/Auxiliary/Build/vcvars32.bat")
        set(VCVARS32_CMD "call \"C:/Program Files (x86)/Microsoft Visual Studio/2022/BuildTools/VC/Auxiliary/Build/vcvars32.bat\" >nul")
    endif()

    if(VCVARS32_CMD)
        if(EXISTS "${P3D_GAUGES_INC}/gauges.h")
            set(GAUGES_SDK_INC "${P3D_GAUGES_INC}")
        elseif(FSX_INSTALL_ROOT AND EXISTS "${FSX_INSTALL_ROOT}/SDK/SimObject Creation Kit/Panels and Gauges SDK/inc/gauges.h")
            set(GAUGES_SDK_INC "${FSX_INSTALL_ROOT}/SDK/SimObject Creation Kit/Panels and Gauges SDK/inc")
        else()
            set(GAUGES_SDK_INC "")
        endif()
        set(GAUGE32_BIN "${CMAKE_BINARY_DIR}/bin")
        set(GAUGE32_SCRIPT "${CMAKE_BINARY_DIR}/build_gauge32.bat")
        file(WRITE "${GAUGE32_SCRIPT}"
            "@echo off\r\n"
            "${VCVARS32_CMD}\r\n"
            "cl /nologo /EHsc /O2 /LD /Fe:\"${GAUGE32_BIN}/gauge32_probe.dll\" /Fo:\"${CMAKE_BINARY_DIR}/gauge32_probe.obj\" \"${CMAKE_SOURCE_DIR}/tools/gauge32_probe.cpp\"\r\n"
            "if errorlevel 1 exit /b %errorlevel%\r\n")
        if(GAUGES_SDK_INC)
            message(STATUS "32-bit gauge surrogate SDK headers: ${GAUGES_SDK_INC}")
            file(APPEND "${GAUGE32_SCRIPT}"
                "cl /nologo /EHsc /O2 /I \"${GAUGES_SDK_INC}\" /Fe:\"${GAUGE32_BIN}/gauge_host32.exe\" /Fo:\"${CMAKE_BINARY_DIR}/gauge_host32.obj\" \"${CMAKE_SOURCE_DIR}/tools/gauge_host32.cpp\" user32.lib gdi32.lib\r\n"
                "if errorlevel 1 exit /b %errorlevel%\r\n"
                "cl /nologo /EHsc /O2 /LD /I \"${GAUGES_SDK_INC}\" /Fe:\"${GAUGE32_BIN}/legacy_gauge.dll\" /Fo:\"${CMAKE_BINARY_DIR}/legacy_gauge.obj\" \"${CMAKE_SOURCE_DIR}/tools/legacy_gauge.cpp\" user32.lib gdi32.lib\r\n"
                "if errorlevel 1 exit /b %errorlevel%\r\n")
        else()
            message(STATUS "No gauges.h found: building gauge32_probe.dll only (gauge_host32.exe/legacy_gauge.dll require an FSX-compatible SDK)")
        endif()
        add_custom_target(gauge_host32 ALL
            COMMAND cmd /c "${GAUGE32_SCRIPT}"
            COMMENT "Building 32-bit gauge surrogate")
        add_dependencies(fsx_host_stub gauge_host32)

        if(GAUGES_SDK_INC)
            add_executable(gauge_bridge_test
                tests/gauge_bridge_test.cpp
                fsx_gauge_bridge.cpp
                fsx_gauge_render.cpp
            )
            add_dependencies(gauge_bridge_test gauge_host32)
            add_test(NAME gauge_bridge_test COMMAND gauge_bridge_test)
        endif()
    endif()
endif()

# ---------------------------------------------------------------------------
# 64-bit Native Boeing 737-800 AFDS & MCP core module + unit tests
# ---------------------------------------------------------------------------
add_library(afds_core STATIC
    src/systems/afds/FlightPID.cpp
    src/systems/afds/AFDSController.cpp
)
target_include_directories(afds_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src/systems/afds")
target_link_libraries(fsx_host_stub PRIVATE afds_core)

add_executable(afds_test
    tests/afds_test.cpp
)
target_link_libraries(afds_test PRIVATE afds_core)
add_test(NAME afds_test COMMAND afds_test)

# ---------------------------------------------------------------------------
# 64-bit Native Navigation Database, Flight Planner, fs9gps & ATC modules
# ---------------------------------------------------------------------------
add_library(nav_core STATIC
    src/systems/nav/NavDatabase.cpp
    src/systems/nav/McduWindow.cpp
)
target_include_directories(nav_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src/systems/nav")
target_link_libraries(nav_core PUBLIC gdiplus user32 gdi32)

add_library(atc_core STATIC
    src/systems/atc/ATCController.cpp
)
target_include_directories(atc_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src/systems/atc")
target_link_libraries(atc_core PUBLIC nav_core)

target_link_libraries(fsx_host_stub PRIVATE nav_core atc_core)

add_executable(nav_atc_test
    tests/nav_atc_test.cpp
)
target_link_libraries(nav_atc_test PRIVATE nav_core atc_core afds_core)
add_test(NAME nav_atc_test COMMAND nav_atc_test)
