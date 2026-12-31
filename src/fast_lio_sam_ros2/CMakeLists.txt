cmake_minimum_required(VERSION 3.16)
project(fast_lio_sam_ros2 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters features registration kdtree search)
find_package(Eigen3 REQUIRED)
find_package(GTSAM REQUIRED)
find_package(OpenMP REQUIRED)
list(APPEND CMAKE_MODULE_PATH /usr/share/cmake/geographiclib)
find_package(GeographicLib REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SaveMap.srv"
  "srv/SavePose.srv"
)

add_library(fastlio_session STATIC src/sessionGraph.cpp src/mapExtension.cpp)
target_include_directories(fastlio_session PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(fastlio_session PUBLIC Eigen3::Eigen ${PCL_LIBRARIES} gtsam)

add_executable(fastlio_sam_mapping
  src/laserMapping.cpp
  src/preprocess.cpp
  include/ikd-Tree/ikd_Tree.cpp
)
target_include_directories(fastlio_sam_mapping PRIVATE
  include ${PCL_INCLUDE_DIRS} ${GeographicLib_INCLUDE_DIRS}
)
target_compile_definitions(fastlio_sam_mapping PRIVATE
  ROOT_DIR="${CMAKE_CURRENT_SOURCE_DIR}/"
  MP_PROC_NUM=1
)
target_link_libraries(fastlio_sam_mapping
  fastlio_session ${GeographicLib_LIBRARIES}
  OpenMP::OpenMP_CXX
)
if(COMMAND rosidl_get_typesupport_target)
  rosidl_get_typesupport_target(cpp_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
  target_link_libraries(fastlio_sam_mapping "${cpp_typesupport}")
else()
  rosidl_target_interfaces(fastlio_sam_mapping ${PROJECT_NAME} rosidl_typesupport_cpp)
endif()
ament_target_dependencies(fastlio_sam_mapping
  rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs visualization_msgs tf2 tf2_ros pcl_conversions
)

add_library(fastlio_global_search STATIC
  src/globalRelocalization.cpp
  vendor/bbs3d/src/voxelmaps.cpp
)
target_include_directories(fastlio_global_search PRIVATE
  include ${PCL_INCLUDE_DIRS} vendor/bbs3d/include vendor/lidar_localization/include
)
target_link_libraries(fastlio_global_search PUBLIC Eigen3::Eigen ${PCL_LIBRARIES} OpenMP::OpenMP_CXX)

add_executable(fastlio_sam_localization src/mapLocalization.cpp)
target_include_directories(fastlio_sam_localization PRIVATE include ${PCL_INCLUDE_DIRS})
target_link_libraries(fastlio_sam_localization fastlio_session fastlio_global_search)
ament_target_dependencies(fastlio_sam_localization
  rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs message_filters tf2 tf2_ros pcl_conversions
)

if(BUILD_TESTING)
  enable_testing()
  add_executable(fastlio_session_test test/session_backend_test.cpp)
  target_include_directories(fastlio_session_test PRIVATE include src ${PCL_INCLUDE_DIRS})
  target_link_libraries(fastlio_session_test fastlio_session fastlio_global_search)
  add_test(NAME fastlio_session_backend COMMAND fastlio_session_test)
endif()

install(TARGETS fastlio_sam_mapping fastlio_sam_localization DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})
install(FILES vendor/bbs3d/LICENSE DESTINATION share/${PROJECT_NAME}/licenses RENAME 3d-bbs.txt)
install(FILES vendor/lidar_localization/LICENSE DESTINATION share/${PROJECT_NAME}/licenses
  RENAME lidar_localization_ros2.txt)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
