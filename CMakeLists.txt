# FabricSimulator: C++ physics core compiled to WebAssembly for the web app in web/.
#
#   Native (unit tests):   cmake --preset release && cmake --build --preset release && ctest --preset release
#   WebAssembly module:    emcmake cmake --preset wasm && cmake --build --preset wasm
#                          (or simply `npm run build` / `npm run dev` inside web/)
cmake_minimum_required(VERSION 3.21) # CMakePresets.json schema v3
project(FabricSimulator VERSION 3.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(FABRIC_SANITIZE "Build with AddressSanitizer + UndefinedBehaviorSanitizer (native only)" OFF)

if(MSVC)
  set(FABRIC_WARNINGS /W4)
else()
  set(FABRIC_WARNINGS -Wall -Wextra -Wpedantic -Wshadow)
endif()

if(FABRIC_SANITIZE)
  if(MSVC OR EMSCRIPTEN)
    message(FATAL_ERROR "FABRIC_SANITIZE is only supported for native GCC/Clang builds")
  endif()
  # float-cast-overflow is not part of -fsanitize=undefined on Clang; the self-collision hash relies on it.
  set(FABRIC_SANITIZERS -fsanitize=address,undefined,float-cast-overflow)
  add_compile_options(${FABRIC_SANITIZERS} -fno-sanitize-recover=all -fno-omit-frame-pointer)
  add_link_options(${FABRIC_SANITIZERS})
endif()

# ---- Physics core: no platform or third-party dependencies -------------------------
add_library(fabric_core STATIC
  src/core/Builders.cpp
  src/core/Colliders.cpp
  src/core/DisplayMesh.cpp
  src/core/Integrators.cpp
  src/core/MeshIO.cpp
  src/core/ParticleSystem.cpp
  src/core/Scenarios.cpp
  src/core/Simulation.cpp
  src/core/Subdivision.cpp)
target_include_directories(fabric_core PUBLIC src)
target_compile_options(fabric_core PRIVATE ${FABRIC_WARNINGS})

if(EMSCRIPTEN)
  # ---- WebAssembly module for the web app ------------------------------------------
  # Output: web/src/generated/fabric.mjs (wasm embedded) + fabric.d.mts (TypeScript types).
  set(FABRIC_WEB_OUT ${CMAKE_SOURCE_DIR}/web/src/generated)
  add_executable(fabric_wasm src/wasm/bindings.cpp)
  target_link_libraries(fabric_wasm PRIVATE fabric_core)
  target_compile_options(fabric_wasm PRIVATE ${FABRIC_WARNINGS})
  set_target_properties(fabric_wasm PROPERTIES
    OUTPUT_NAME fabric
    SUFFIX .mjs
    RUNTIME_OUTPUT_DIRECTORY ${FABRIC_WEB_OUT})
  target_link_options(fabric_wasm PRIVATE
    -lembind
    -sMODULARIZE=1
    -sEXPORT_ES6=1
    -sSINGLE_FILE=1
    -sENVIRONMENT=web,node
    -sALLOW_MEMORY_GROWTH=1
    -sEXPORTED_RUNTIME_METHODS=HEAPF32,HEAPU32
    --emit-tsd ${FABRIC_WEB_OUT}/fabric.d.mts)
else()
  # ---- Native unit tests ------------------------------------------------------------
  enable_testing()
  add_executable(run_tests
    tests/test_main.cpp
    tests/test_display.cpp
    tests/test_forces.cpp
    tests/test_geometry.cpp
    tests/test_integrators.cpp
    tests/test_scenarios.cpp
    tests/test_simulation.cpp
    tests/test_subdivision.cpp)
  target_link_libraries(run_tests PRIVATE fabric_core)
  target_include_directories(run_tests PRIVATE tests)
  target_compile_options(run_tests PRIVATE ${FABRIC_WARNINGS})
  add_test(NAME unit_tests COMMAND run_tests)
endif()
