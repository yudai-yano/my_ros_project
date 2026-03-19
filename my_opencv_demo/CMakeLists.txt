cmake_minimum_required(VERSION 3.8)
project(my_opencv_demo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(Ceres REQUIRED)
find_package(open3d_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(image_generate_pub src/image_generate_pub.cpp)
ament_target_dependencies(image_generate_pub rclcpp std_msgs sensor_msgs cv_bridge image_transport OpenCV)
install(TARGETS image_generate_pub DESTINATION lib/${PROJECT_NAME})

add_executable(image_sub_view src/image_sub_view.cpp)
ament_target_dependencies(image_sub_view rclcpp std_msgs sensor_msgs cv_bridge image_transport OpenCV)
install(TARGETS image_sub_view DESTINATION lib/${PROJECT_NAME})

add_executable(point_cloud_test src/point_cloud_test.cpp)
ament_target_dependencies(point_cloud_test rclcpp std_msgs sensor_msgs cv_bridge image_transport OpenCV pcl_conversions)
install(TARGETS point_cloud_test DESTINATION lib/${PROJECT_NAME})

add_executable(ros_cpp_test src/ros_cpp_test.cpp)
ament_target_dependencies(ros_cpp_test rclcpp std_msgs sensor_msgs cv_bridge image_transport OpenCV pcl_conversions)
install(TARGETS ros_cpp_test DESTINATION lib/${PROJECT_NAME})

add_executable(pub_sub_point_cloud src/pub_sub_point_cloud.cpp)
ament_target_dependencies(pub_sub_point_cloud rclcpp std_msgs sensor_msgs cv_bridge image_transport OpenCV pcl_conversions)
install(TARGETS pub_sub_point_cloud DESTINATION lib/${PROJECT_NAME})

add_executable(pub_sub_point_cloud2 src/pub_sub_point_cloud2.cpp)
ament_target_dependencies(pub_sub_point_cloud2 rclcpp std_msgs sensor_msgs cv_bridge image_transport OpenCV pcl_conversions)
install(TARGETS pub_sub_point_cloud2 DESTINATION lib/${PROJECT_NAME})

add_executable(recognition_aruco_marker src/recognition_aruco_marker.cpp)
ament_target_dependencies(recognition_aruco_marker rclcpp std_msgs sensor_msgs cv_bridge image_transport OpenCV pcl_conversions)
install(TARGETS recognition_aruco_marker DESTINATION lib/${PROJECT_NAME})

add_executable(pub_sub_communi_test src/pub_sub_communi_test.cpp)
ament_target_dependencies(pub_sub_communi_test rclcpp std_msgs sensor_msgs cv_bridge image_transport OpenCV pcl_conversions)
install(TARGETS pub_sub_communi_test DESTINATION lib/${PROJECT_NAME})

add_executable(matcher_node src/matcher_node.cpp)
ament_target_dependencies(matcher_node rclcpp std_msgs sensor_msgs cv_bridge image_transport OpenCV pcl_conversions Ceres open3d_conversions)
install(TARGETS matcher_node DESTINATION lib/${PROJECT_NAME})

add_executable(match_ICP src/match_ICP.cpp)
ament_target_dependencies(match_ICP rclcpp std_msgs sensor_msgs cv_bridge image_transport OpenCV pcl_conversions Ceres open3d_conversions)
install(TARGETS match_ICP DESTINATION lib/${PROJECT_NAME})

add_executable(display_test src/display_test.cpp)
ament_target_dependencies(display_test rclcpp std_msgs sensor_msgs pcl_conversions)
install(TARGETS display_test DESTINATION lib/${PROJECT_NAME})

add_executable(display_CAD src/display_CAD.cpp)
ament_target_dependencies(display_CAD rclcpp std_msgs sensor_msgs geometry_msgs OpenCV cv_bridge image_transport Eigen3 PCL pcl_conversions open3d_conversions)
install(TARGETS display_CAD DESTINATION lib/${PROJECT_NAME})

add_executable(display_CAD_external src/display_CAD_external.cpp)
ament_target_dependencies(display_CAD_external rclcpp std_msgs sensor_msgs geometry_msgs OpenCV cv_bridge image_transport Eigen3 PCL pcl_conversions open3d_conversions)
install(TARGETS display_CAD_external DESTINATION lib/${PROJECT_NAME})

add_executable(CAD_display_layer src/CAD_display_layer.cpp)
ament_target_dependencies(CAD_display_layer rclcpp std_msgs sensor_msgs geometry_msgs OpenCV cv_bridge image_transport Eigen3 PCL pcl_conversions open3d_conversions)
install(TARGETS CAD_display_layer DESTINATION lib/${PROJECT_NAME})

add_executable(CAD_display_trial src/CAD_display_trial.cpp)
ament_target_dependencies(CAD_display_trial rclcpp std_msgs sensor_msgs geometry_msgs OpenCV cv_bridge image_transport Eigen3 PCL pcl_conversions open3d_conversions)
install(TARGETS CAD_display_trial DESTINATION lib/${PROJECT_NAME})

add_executable(deformation src/deformation.cpp)
ament_target_dependencies(deformation rclcpp std_msgs sensor_msgs geometry_msgs OpenCV cv_bridge image_transport Eigen3 PCL pcl_conversions open3d_conversions)
install(TARGETS deformation DESTINATION lib/${PROJECT_NAME})

add_executable(deformation_PBD src/deformation_PBD.cpp)
ament_target_dependencies(deformation_PBD rclcpp std_msgs sensor_msgs geometry_msgs OpenCV cv_bridge image_transport Eigen3 PCL pcl_conversions open3d_conversions)
install(TARGETS deformation_PBD DESTINATION lib/${PROJECT_NAME})

target_link_libraries(
  matcher_node # <-- あなたの実行ファイル名
  ${ament_cmake_libraries}
  ${PCL_LIBRARIES}
  ${CERES_LIBRARIES} # <-- これがCeresライブラリをリンクする重要な命令です
)

target_link_libraries(
  match_ICP # <-- あなたの実行ファイル名
  ${ament_cmake_libraries}
  ${PCL_LIBRARIES}
  ${CERES_LIBRARIES} # <-- これがCeresライブラリをリンクする重要な命令です
)

install(
  DIRECTORY launch 
  DESTINATION share/${PROJECT_NAME}/
)
ament_python_install_package(src)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
