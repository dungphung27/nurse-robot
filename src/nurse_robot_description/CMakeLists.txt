cmake_minimum_required(VERSION 3.8)
project(nurse_robot_description)

find_package(ament_cmake REQUIRED)

install(
    DIRECTORY
        urdf
        meshes
        launch
        config
        rviz
    DESTINATION share/${PROJECT_NAME}
)

# BEGIN NURSE V3 STANDARD SIMULATION

find_package(gazebo REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(nurse_flat_base SHARED src/nurse_flat_base.cpp)
target_compile_features(nurse_flat_base PUBLIC cxx_std_17)
target_include_directories(nurse_flat_base PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_directories(nurse_flat_base PRIVATE ${GAZEBO_LIBRARY_DIRS})
target_link_libraries(nurse_flat_base ${GAZEBO_LIBRARIES})
ament_target_dependencies(nurse_flat_base gazebo_ros rclcpp geometry_msgs nav_msgs tf2_ros)
install(TARGETS nurse_flat_base LIBRARY DESTINATION lib)
install(PROGRAMS
  scripts/nurse_control_gui_v2.py
  scripts/mecanum_sim_unlimited_relay_v2.py
  DESTINATION lib/${PROJECT_NAME})
# END NURSE V3 STANDARD SIMULATION

ament_package()
