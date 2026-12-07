# Offline renderer: runs the engine-sim physics + synthesizer headless and
# writes the audio to a .wav file. Does not depend on delta-studio/DirectX,
# so it builds on Windows, Linux and macOS.
#
#   cmake -S tools/offline_render -B build-offline -DCMAKE_BUILD_TYPE=Release
#   cmake --build build-offline -j
#   (run from the repository's assets/ folder)
#   ../build-offline/engine-sim-render engines/atg-video-2/07_gm_ls.mr ls.wav

cmake_minimum_required(VERSION 3.10)
project(engine-sim-offline-render CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif ()

# The original code base targets MSVC. On other compilers map the MSVC-only
# keyword. Use clang on Linux/macOS: piranha relies on explicit template
# specializations at class scope, which GCC rejects.
if (NOT MSVC)
    add_compile_definitions("__forceinline=inline" "__int64=long long")
    add_compile_options("SHELL:-include cstring" "SHELL:-include cstdlib" "SHELL:-include cmath" "SHELL:-include algorithm" "SHELL:-include cstdint")
    if (CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        # MSVC-style late template parsing (simple-2d-constraint-solver needs it)
        add_compile_options(-fdelayed-template-parsing -w)
    endif ()
endif ()

set(ES_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)
set(DEPS ${ES_ROOT}/dependencies/submodules)

# ---- piranha (scripting language) ----
find_package(FLEX REQUIRED)
find_package(BISON REQUIRED)
flex_target(lexer ${DEPS}/piranha/flex-bison/scanner.l
    ${CMAKE_CURRENT_BINARY_DIR}/scanner.auto.cpp
    DEFINES_FILE ${CMAKE_CURRENT_BINARY_DIR}/scanner.auto.h)
bison_target(parser ${DEPS}/piranha/flex-bison/specification.y
    ${CMAKE_CURRENT_BINARY_DIR}/parser.auto.cpp
    DEFINES_FILE ${CMAKE_CURRENT_BINARY_DIR}/parser.auto.h)
add_flex_bison_dependency(lexer parser)

find_package(Boost 1.40 COMPONENTS filesystem REQUIRED)

file(GLOB PIRANHA_SRC ${DEPS}/piranha/src/*.cpp)
add_library(piranha-offline STATIC ${PIRANHA_SRC}
    ${BISON_parser_OUTPUTS} ${FLEX_lexer_OUTPUTS})
target_include_directories(piranha-offline PUBLIC
    ${CMAKE_CURRENT_BINARY_DIR}
    ${DEPS}/piranha/dependencies/libraries/flex/include
    ${DEPS}/piranha/include)
target_link_libraries(piranha-offline PUBLIC Boost::filesystem)

# ---- simple-2d-constraint-solver ----
file(GLOB SCS_SRC ${DEPS}/simple-2d-constraint-solver/src/*.cpp)
add_library(scs-offline STATIC ${SCS_SRC})

# ---- csv-io ----
add_library(csv-io-offline STATIC
    ${DEPS}/csv-io/src/csv_data.cpp
    ${DEPS}/csv-io/src/information.cpp)

# ---- engine-sim core (no UI) ----
set(ES_CORE_SRC
    audio_buffer camshaft crankshaft combustion_chamber connecting_rod
    convolution_filter cylinder_bank cylinder_head delay_filter
    derivative_filter direct_throttle_linkage dynamometer engine
    exhaust_system feedback_comb_filter filter fuel function gas_pipe gas_system
    gaussian_filter governor ignition_module impulse_response intake
    jitter_filter leveling_filter low_pass_filter part piston
    pipe_network piston_engine_simulator simulator standard_valvetrain starter_motor
    synthesizer throttle transmission utilities valvetrain vehicle
    vehicle_drag_constraint vtec_valvetrain)
set(ES_CORE_FILES "")
foreach (f ${ES_CORE_SRC})
    list(APPEND ES_CORE_FILES ${ES_ROOT}/src/${f}.cpp)
endforeach ()

add_library(engine-sim-core-offline STATIC ${ES_CORE_FILES}
    ${ES_ROOT}/scripting/src/channel_types.cpp
    ${ES_ROOT}/scripting/src/compiler.cpp
    ${ES_ROOT}/scripting/src/engine_context.cpp
    ${ES_ROOT}/scripting/src/language_rules.cpp)
target_include_directories(engine-sim-core-offline PUBLIC ${DEPS})
target_compile_definitions(engine-sim-core-offline PUBLIC ATG_ENGINE_SIM_PIRANHA_ENABLED)
target_link_libraries(engine-sim-core-offline PUBLIC
    piranha-offline scs-offline csv-io-offline)

find_package(Threads REQUIRED)
add_executable(engine-sim-render main.cpp)
target_link_libraries(engine-sim-render engine-sim-core-offline Threads::Threads)
if (NOT MSVC AND NOT APPLE)
    # units.h/constants.h use `extern constexpr` in headers (MSVC semantics);
    # the duplicated definitions are identical.
    target_link_options(engine-sim-render PRIVATE -Wl,--allow-multiple-definition)
endif ()

# Dynamometer and loop recorder for games (same output as the tools of the
# ATV Offroad Fury 4 remake). They run from the assets/ folder of this tree.
foreach (tool dyno gravar)
    add_executable(engine-sim-${tool} ${tool}.cpp)
    target_link_libraries(engine-sim-${tool} engine-sim-core-offline Threads::Threads)
    target_compile_definitions(engine-sim-${tool} PRIVATE ES_DIR="${ES_ROOT}/assets")
    if (NOT MSVC AND NOT APPLE)
        target_link_options(engine-sim-${tool} PRIVATE -Wl,--allow-multiple-definition)
    endif ()
endforeach ()

# Checks of the 1D exhaust pipe solver against textbook results
add_executable(gas-pipe-test ../gas_pipe_test/main.cpp ${ES_ROOT}/src/gas_pipe.cpp)
