cmake_minimum_required(VERSION 3.24)
project(ChassisPID CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ON：使用者檔案改從 .reference/core/src 編譯（參考解答，git 忽略）
option(CHASSIS_USE_REFERENCE "Build core from .reference/" OFF)

enable_testing()

# 全域警告旗標
add_compile_options(-Wall -Wextra -Wpedantic)

add_subdirectory(core)
add_subdirectory(sim)
add_subdirectory(tests)
