cmake_minimum_required(VERSION 3.22)
project(intercept_sim CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(sim src/main.cpp)
target_compile_options(sim PRIVATE -Wall -Wextra -O2)

add_executable(seeker src/seeker_image.cpp)
target_compile_options(seeker PRIVATE -Wall -Wextra -O2)

# --- unit tests (Catch2, header-only) ---
enable_testing()
add_executable(tests tests/tests.cpp)
target_include_directories(tests PRIVATE src tests)
target_compile_options(tests PRIVATE -Wall -Wextra -O2)
add_test(NAME unit COMMAND tests)
