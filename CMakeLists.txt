cmake_minimum_required(VERSION 3.5)
project(stage_ros2)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(std_msgs REQUIRED)
find_package(spatial_msgs REQUIRED)
find_package(stage REQUIRED)

find_package(Boost REQUIRED COMPONENTS system thread)

ament_package()

include_directories(include)

# Add spatial_sim library
add_library(spatial_sim src/spatial_sim.cpp)
target_include_directories(spatial_sim PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(spatial_sim
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs
)


# Declare a cpp executable
add_executable(stageros src/stageros.cpp)
set(${PROJECT_NAME}_extra_libs "")
if(UNIX AND NOT APPLE)
  set(${PROJECT_NAME}_extra_libs dl)
endif()
ament_target_dependencies(stageros
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs
  std_srvs
  tf2
  tf2_geometry_msgs
  tf2_ros
  stage
)
target_include_directories(stageros PRIVATE
  ${Boost_INCLUDE_DIRS}
  ${STAGE_INCLUDE_DIRS}
)
target_link_libraries(stageros
  ${Boost_LIBRARIES}
  ${STAGE_LIBRARIES}
  ${${PROJECT_NAME}_extra_libs}
)


add_executable(stageros_spatial_field src/stageros_spatial_field.cpp)
ament_target_dependencies(stageros_spatial_field
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs
  std_srvs
  spatial_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
  stage
)
target_include_directories(stageros_spatial_field PRIVATE
  ${Boost_INCLUDE_DIRS}
  ${STAGE_INCLUDE_DIRS}
)
target_link_libraries(stageros_spatial_field
  spatial_sim
  ${Boost_LIBRARIES}
  ${STAGE_LIBRARIES}
  ${${PROJECT_NAME}_extra_libs}
)



if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_stageros test/spatial_sim_test.cpp)
  
  ament_target_dependencies(test_stageros
    rclcpp
    std_msgs
    sensor_msgs
    spatial_msgs
    nav_msgs
  )

  include_directories(include)
  target_include_directories(test_stageros PRIVATE
    ${Boost_INCLUDE_DIRS}
    ${STAGE_INCLUDE_DIRS}
  )
  target_link_libraries(test_stageros
    spatial_sim
    ${Boost_LIBRARIES}
    ${STAGE_LIBRARIES}
    ${${PROJECT_NAME}_extra_libs}
  )
endif()



## Install

install(
  DIRECTORY
  world
  rviz
  test
  DESTINATION
    share/${PROJECT_NAME}/)

install(PROGRAMS scripts/upgrade-world.sh
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS stageros stageros_spatial_field
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS spatial_sim
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(DIRECTORY rviz
  DESTINATION share/${PROJECT_NAME})

install(DIRECTORY world
  DESTINATION share/${PROJECT_NAME})
