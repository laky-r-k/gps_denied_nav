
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
add_executable(cam_reader src/cam_reader.cpp)

ament_target_dependencies(cam_reader
    rclcpp
    sensor_msgs
)

install(TARGETS cam_reader
    DESTINATION lib/${PROJECT_NAME}
)

find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(visual_odometry src/visual_odometry.cpp)

target_compile_features(visual_odometry PRIVATE cxx_std_17)

ament_target_dependencies(visual_odometry
    rclcpp
    sensor_msgs
    geometry_msgs
    nav_msgs
    std_msgs
    cv_bridge
)

target_include_directories(visual_odometry PRIVATE
    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(visual_odometry ${OpenCV_LIBS})

install(TARGETS visual_odometry
    DESTINATION lib/${PROJECT_NAME}
    )


include(navigation.cmake)
ament_package()

