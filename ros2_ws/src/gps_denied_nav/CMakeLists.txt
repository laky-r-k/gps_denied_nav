
cmake_minimum_required(VERSION 3.8)
project(gps_denied_nav)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(gpsdeniednav src/gpsdeniednav.cpp)

ament_target_dependencies(gpsdeniednav
  rclcpp
  sensor_msgs
  nav_msgs
)

target_link_libraries(gpsdeniednav
  Eigen3::Eigen
)

install(TARGETS
  gpsdeniednav
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

