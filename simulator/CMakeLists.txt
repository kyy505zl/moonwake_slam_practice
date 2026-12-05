cmake_minimum_required(VERSION 3.8)
project(moonwake_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
pkg_check_modules(TINYXML2 REQUIRED IMPORTED_TARGET tinyxml2)

add_executable(ros_interface src/ros_interface.cpp)
ament_target_dependencies(ros_interface
  ament_index_cpp geometry_msgs rclcpp rosgraph_msgs sensor_msgs tf2 tf2_ros)
target_link_libraries(ros_interface PkgConfig::TINYXML2)

add_executable(verify_sensors tools/verify_sensors.cpp)
ament_target_dependencies(verify_sensors geometry_msgs rclcpp rosgraph_msgs sensor_msgs tf2_msgs)
target_link_libraries(verify_sensors nlohmann_json::nlohmann_json)

foreach(executable ros_interface verify_sensors)
  target_compile_features(${executable} PRIVATE cxx_std_17)
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(${executable} PRIVATE -Wall -Wextra -Wpedantic)
  endif()
endforeach()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME} FILES_MATCHING PATTERN "*.xml")
install(DIRECTORY worlds models DESTINATION share/${PROJECT_NAME})
install(TARGETS ros_interface verify_sensors
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(mvsim-simulator REQUIRED)
  add_executable(check_contacts tools/check_contacts.cpp)
  target_compile_features(check_contacts PRIVATE cxx_std_17)
  target_link_libraries(check_contacts PRIVATE mvsim::mvsim-simulator ament_index_cpp::ament_index_cpp)
  add_test(NAME corridor_contacts_and_keyboard
    COMMAND check_contacts "${CMAKE_CURRENT_SOURCE_DIR}/worlds/corridor_a.world.xml")
endif()

ament_package()
