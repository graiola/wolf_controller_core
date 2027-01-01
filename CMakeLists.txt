cmake_minimum_required(VERSION 3.16)
project(wolf_controller_core)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(ament_cmake REQUIRED)

find_package(Eigen3 REQUIRED)
set(dependencies wolf_wbid wolf_estimation wolf_controller_utils)
foreach(dependency IN LISTS dependencies)
  find_package(${dependency} REQUIRED)
endforeach()

add_library(wpg SHARED
  src/wpg/com_planner.cpp src/wpg/foot_state_machine.cpp
  src/wpg/foot_trajectory_ellipse.cpp src/wpg/foot_trajectory_interface.cpp
  src/wpg/footholds_planner.cpp src/wpg/gait_generator.cpp)
add_library(controller_core SHARED
  src/controller_core.cpp src/state_machine.cpp src/state_estimator.cpp
  src/impedance.cpp src/terrain_estimator.cpp src/force_estimator.cpp)
foreach(target wpg controller_core)
  target_include_directories(${target} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  target_link_libraries(${target} Eigen3::Eigen)
  ament_target_dependencies(${target} ${dependencies})
endforeach()
target_link_libraries(controller_core wpg)

if(BUILD_TESTING)
  enable_testing()
  add_executable(posture_transition_test test/posture_transition_test.cpp)
  target_include_directories(posture_transition_test PRIVATE include)
  add_test(NAME posture_transition_test COMMAND posture_transition_test)
  add_executable(contact_force_frames_test test/contact_force_frames_test.cpp)
  target_include_directories(contact_force_frames_test PRIVATE include)
  target_link_libraries(contact_force_frames_test Eigen3::Eigen)
  add_test(NAME contact_force_frames_test COMMAND contact_force_frames_test)
  add_executable(foot_trajectory_lifetime_test
    test/foot_trajectory_lifetime_test.cpp
    src/wpg/foot_trajectory_interface.cpp src/wpg/foot_trajectory_ellipse.cpp)
  target_include_directories(foot_trajectory_lifetime_test PRIVATE include)
  target_link_libraries(foot_trajectory_lifetime_test Eigen3::Eigen)
  ament_target_dependencies(foot_trajectory_lifetime_test wolf_controller_utils)
  add_test(NAME foot_trajectory_lifetime_test COMMAND foot_trajectory_lifetime_test)
  add_executable(measured_touchdown_test test/measured_touchdown_test.cpp
    src/wpg/gait_generator.cpp src/wpg/foot_state_machine.cpp
    src/wpg/foot_trajectory_interface.cpp src/wpg/foot_trajectory_ellipse.cpp)
  target_include_directories(measured_touchdown_test PRIVATE include)
  target_link_libraries(measured_touchdown_test Eigen3::Eigen)
  ament_target_dependencies(measured_touchdown_test wolf_controller_utils)
  add_test(NAME measured_touchdown_test COMMAND measured_touchdown_test)
  add_executable(controller_core_process_test test/controller_core_process_test.cpp)
  target_include_directories(controller_core_process_test PRIVATE include)
  target_link_libraries(controller_core_process_test controller_core)
  ament_target_dependencies(controller_core_process_test ${dependencies})
  add_test(NAME controller_core_process_test COMMAND controller_core_process_test)
  add_executable(state_machine_transition_test test/state_machine_transition_test.cpp)
  target_link_libraries(state_machine_transition_test controller_core)
  ament_target_dependencies(state_machine_transition_test ${dependencies})
  add_test(NAME state_machine_transition_test COMMAND state_machine_transition_test)
endif()

install(DIRECTORY include/${PROJECT_NAME} DESTINATION include)
install(TARGETS wpg controller_core ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
ament_export_dependencies(Eigen3 ${dependencies})
ament_export_include_directories(include)
ament_export_libraries(wpg controller_core)
ament_package()
