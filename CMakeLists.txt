cmake_minimum_required(VERSION 3.14)
project(RoutePlanner CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Optimised release build by default
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options(-Wall -Wextra -O2)

# ── Main router executable ────────────────────────────────────────────────
add_executable(router src/main.cpp)
target_include_directories(router PRIVATE src)

# ── Unit tests ────────────────────────────────────────────────────────────
add_executable(tests tests/test_basic.cpp)
target_include_directories(tests PRIVATE src)

enable_testing()
add_test(NAME BasicTests COMMAND tests)
