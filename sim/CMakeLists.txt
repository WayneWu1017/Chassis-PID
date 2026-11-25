# chassis_sim_lib：馬達／車體模擬器（double、可用 STL；不受核心的嵌入式限制）
add_library(chassis_sim_lib STATIC
  dc_motor.cpp
  pwm.cpp
  encoder.cpp
  diff_drive_plant.cpp
  log.cpp
  scenarios.cpp
  metrics.cpp
)

# 以專案根目錄為 include 根：#include "sim/dc_motor.hpp"
# chassis_core 帶來 config/（robot_params.hpp）與 core/include
target_include_directories(chassis_sim_lib PUBLIC ${CMAKE_SOURCE_DIR})
target_link_libraries(chassis_sim_lib PUBLIC chassis_core)

# chassis_sim：命令列工具，執行一個情境並輸出 CSV（見 main.cpp 的用法）
add_executable(chassis_sim main.cpp)
target_link_libraries(chassis_sim PRIVATE chassis_sim_lib)
