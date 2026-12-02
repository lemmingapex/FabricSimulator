# FabricSimulator build. Use the presets in CMakePresets.json:
#
#   cmake --preset release && cmake --build --preset release && ctest --preset release
#
# Presets: release, debug, sanitize (ASan + UBSan), headless (no OpenGL). Output goes to build/<preset>/.
cmake_minimum_required(VERSION 3.21) # CMakePresets.json schema v3
project(FabricSimulator VERSION 2.0.0 LANGUAGES CXX)
if(APPLE)
  enable_language(OBJCXX) # src/app/MacInput.mm: scroll and pinch input that Apple's GLUT lacks
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(FABRIC_BUILD_GUI "Build the OpenGL/GLUT viewer (FabricSimulator)" ON)
option(FABRIC_BUILD_TESTS "Build the unit tests" ON)
option(FABRIC_SANITIZE "Build everything with AddressSanitizer + UndefinedBehaviorSanitizer" OFF)

if(MSVC)
  set(FABRIC_WARNINGS /W4)
else()
  set(FABRIC_WARNINGS -Wall -Wextra -Wpedantic -Wshadow)
endif()

if(FABRIC_SANITIZE)
  if(MSVC)
    message(FATAL_ERROR "FABRIC_SANITIZE is only supported with GCC/Clang")
  endif()
  # float-cast-overflow is not part of -fsanitize=undefined on Clang; the self-collision hash relies on it.
  set(FABRIC_SANITIZERS -fsanitize=address,undefined,float-cast-overflow)
  add_compile_options(${FABRIC_SANITIZERS} -fno-sanitize-recover=all -fno-omit-frame-pointer)
  add_link_options(${FABRIC_SANITIZERS})
endif()

# ---- Physics core: no OpenGL, no third-party dependencies -------------------------
add_library(fabric_core STATIC
  src/core/Builders.cpp
  src/core/Colliders.cpp
  src/core/Integrators.cpp
  src/core/MeshIO.cpp
  src/core/Options.cpp
  src/core/ParticleSystem.cpp
  src/core/Scenarios.cpp
  src/core/Simulation.cpp
  src/core/Subdivision.cpp)
target_include_directories(fabric_core PUBLIC src)
target_compile_options(fabric_core PRIVATE ${FABRIC_WARNINGS})

# ---- Headless CLI ----------------------------------------------------------------------
add_executable(fabricsim src/cli/main.cpp)
target_link_libraries(fabricsim PRIVATE fabric_core)
target_compile_options(fabricsim PRIVATE ${FABRIC_WARNINGS})

# ---- GUI -------------------------------------------------------------------------------
if(FABRIC_BUILD_GUI)
  set(OpenGL_GL_PREFERENCE LEGACY)
  find_package(OpenGL)
  find_package(GLUT)
  if(OPENGL_FOUND AND GLUT_FOUND)
    add_executable(FabricSimulator src/app/main.cpp src/app/Camera.cpp src/app/Renderer.cpp)
    target_link_libraries(FabricSimulator PRIVATE fabric_core OpenGL::GL OpenGL::GLU GLUT::GLUT)
    target_compile_options(FabricSimulator PRIVATE ${FABRIC_WARNINGS})
    if(APPLE)
      target_compile_definitions(FabricSimulator PRIVATE GL_SILENCE_DEPRECATION)
      target_sources(FabricSimulator PRIVATE src/app/MacInput.mm)
      target_link_libraries(FabricSimulator PRIVATE "-framework AppKit")
    endif()
  else()
    message(WARNING "OpenGL/GLUT not found: building only the headless fabricsim tool. "
                    "Install freeglut (e.g. apt install freeglut3-dev) or use the 'headless' preset.")
  endif()
endif()

# ---- Tests -------------------------------------------------------------------------------
if(FABRIC_BUILD_TESTS)
  enable_testing()
  add_executable(run_tests
    tests/test_main.cpp
    tests/test_forces.cpp
    tests/test_geometry.cpp
    tests/test_integrators.cpp
    tests/test_mat4.cpp
    tests/test_scenarios.cpp
    tests/test_simulation.cpp
    tests/test_subdivision.cpp)
  target_link_libraries(run_tests PRIVATE fabric_core)
  target_include_directories(run_tests PRIVATE tests)
  target_compile_options(run_tests PRIVATE ${FABRIC_WARNINGS})
  add_test(NAME unit_tests COMMAND run_tests)

  # Smoke tests: every scenario runs headless for a short while without blowing up.
  foreach(scenario classic curtain flag tablecloth drape tear trampoline jelly rope pendulum chain)
    add_test(NAME smoke_${scenario} COMMAND fabricsim --scenario ${scenario} --steps 200 --quiet)
  endforeach()
  add_test(NAME smoke_benchmark COMMAND fabricsim --benchmark --steps 20)
endif()
