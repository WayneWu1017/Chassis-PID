# doctest 的 main 只編譯一次，所有測試執行檔共用
add_library(chassis_test_main OBJECT test_main.cpp)
target_include_directories(chassis_test_main PUBLIC ${CMAKE_SOURCE_DIR}/third_party)

# add_chassis_test(name label sources...)
#   建立以 test_main.cpp 為 main、連結 chassis_core 與 chassis_sim_lib 的測試執行檔，
#   並以 LABELS <label> 註冊到 ctest（用 ctest -L <label> 篩選）。
function(add_chassis_test name label)
  add_executable(${name} ${ARGN})
  target_link_libraries(${name} PRIVATE chassis_test_main chassis_core chassis_sim_lib)
  add_test(NAME ${name} COMMAND ${name})
  set_tests_properties(${name} PROPERTIES LABELS ${label})
endfunction()

add_chassis_test(smoke_test smoke smoke_test.cpp)
add_chassis_test(test_sim sim sim_test.cpp)
add_chassis_test(test_stage1 stage1 stage1_estimator_test.cpp)
add_chassis_test(test_stage2 stage2 stage2_pid_test.cpp)
add_chassis_test(test_stage3 stage3 stage3_kinematics_test.cpp)
add_chassis_test(test_stage4 stage4 stage4_odometry_test.cpp)
add_chassis_test(test_stage5 stage5 stage5_motion_test.cpp)
add_chassis_test(test_acceptance acceptance acceptance_test.cpp)
