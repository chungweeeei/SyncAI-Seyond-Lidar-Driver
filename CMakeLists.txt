cmake_minimum_required(VERSION 3.5)
project(seyond)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

add_compile_options(-Ofast)

set(INNO_SDK_PATH src/inno_sdk/)

#-------------------------------------
# Point Type (PointXYZI, PointXYZIT)
#-------------------------------------
set(POINT_TYPE PointXYZIT)

if(${POINT_TYPE} STREQUAL "PointXYZI")
  add_definitions(-DENABLE_XYZI)
elseif(${POINT_TYPE} STREQUAL "PointXYZIT")
  add_definitions(-DENABLE_XYZIT)
endif()


if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wno-format-extra-args -Wno-format)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(PCL REQUIRED)
find_package(message_filters REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(yaml-cpp REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SeyondPacket.msg"
  "msg/SeyondScan.msg"
  DEPENDENCIES std_msgs
)

include_directories(./)

# seyond_node
add_executable(seyond_node
  node/seyond_node.cc
  src/driver/driver_lidar.cc
)

rosidl_target_interfaces(seyond_node ${PROJECT_NAME} "rosidl_typesupport_cpp")

target_include_directories(seyond_node
  PRIVATE
  src/driver
  ${INNO_SDK_PATH}
  ${INNO_SDK_PATH}/apps
  ${INNO_SDK_PATH}/src
  ${PCL_INCLUDE_DIRS}
)

target_link_directories(seyond_node
  PRIVATE
  ${INNO_SDK_PATH}/lib
)

target_link_libraries(seyond_node
  innolidarsdkclient.a
  innolidarsdkcommon.a
  innolidarutils.a
  ${PCL_LIBRARIES}
  ${YAML_CPP_LIBRARIES}
)

ament_target_dependencies(seyond_node
  rclcpp
  PCL
  std_msgs
  sensor_msgs
  message_filters
  pcl_conversions
)

# seyond_test
add_executable(seyond_test
  node/seyond_test.cc
)

rosidl_target_interfaces(seyond_test ${PROJECT_NAME} "rosidl_typesupport_cpp")

ament_target_dependencies(seyond_test
  rclcpp
  PCL
  std_msgs
  sensor_msgs
)

set_target_properties(seyond_node PROPERTIES
  BUILD_WITH_INSTALL_RPATH FALSE
  LINK_FLAGS "-Wl,-rpath,$ORIGIN/")

# install group
install(TARGETS
  seyond_node
  seyond_test
  DESTINATION lib/${PROJECT_NAME}
)
install(FILES
  launch/start.py
  launch/test.py
  launch/start_with_rviz.py
  launch/start_with_config.py
  launch/start_sync_1.py
  launch/start_sync_2lidar.launch.py
  DESTINATION share/${PROJECT_NAME}
)
install(FILES
  rviz/rviz2.rviz
  DESTINATION share/${PROJECT_NAME}/rviz
)
install(FILES
  config/config.yaml
  config/config_2.yaml
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

