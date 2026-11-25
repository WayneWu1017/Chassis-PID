# chassis_core：不依賴平台的控制核心（之後移植到 ESP32）

# 使用者要自己寫的檔案（TODO 空殼）。Task 3 起逐一加入：
#   wheel_speed_estimator.cpp pid.cpp kinematics.cpp odometry.cpp
#   slew_rate_limiter.cpp motion_controller.cpp
set(CHASSIS_STUDENT_FILES
  wheel_speed_estimator.cpp
  pid.cpp
  kinematics.cpp
  odometry.cpp
  slew_rate_limiter.cpp
  motion_controller.cpp
)

# 使用者檔案的來源目錄：一般建置用 core/src 的空殼，參考建置用 .reference/ 的解答
if(CHASSIS_USE_REFERENCE)
  set(CHASSIS_STUDENT_DIR ${CMAKE_SOURCE_DIR}/.reference/core/src)
  if(NOT IS_DIRECTORY ${CHASSIS_STUDENT_DIR})
    message(FATAL_ERROR
      "CHASSIS_USE_REFERENCE=ON but ${CHASSIS_STUDENT_DIR} does not exist")
  endif()
else()
  set(CHASSIS_STUDENT_DIR ${CMAKE_SOURCE_DIR}/core/src)
endif()

list(TRANSFORM CHASSIS_STUDENT_FILES PREPEND "${CHASSIS_STUDENT_DIR}/"
     OUTPUT_VARIABLE CHASSIS_STUDENT_SOURCES)

add_library(chassis_core STATIC
  src/units.cpp
  # 膠水程式（AI 寫好的，不是使用者檔案）：兩種建置都從 core/src 編譯
  src/wheel_speed_loop.cpp
  src/chassis_controller.cpp
  ${CHASSIS_STUDENT_SOURCES}
)

target_include_directories(chassis_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_SOURCE_DIR}/config
)

# 核心模擬嵌入式環境：不用例外、不用 RTTI（只套用在核心本身，測試照常）
target_compile_options(chassis_core PRIVATE -fno-exceptions -fno-rtti)
