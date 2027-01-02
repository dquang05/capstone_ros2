cmake_minimum_required(VERSION 3.16)
project(amr_bt_nodes)

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_library(amr_localization_guard SHARED src/localization_guard.cpp)
target_compile_features(amr_localization_guard PRIVATE cxx_std_17)
target_compile_definitions(amr_localization_guard PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(amr_localization_guard PRIVATE
  behaviortree_cpp::behaviortree_cpp rclcpp::rclcpp ${std_msgs_TARGETS})
install(TARGETS amr_localization_guard LIBRARY DESTINATION lib)
install(
  FILES "${CMAKE_CURRENT_SOURCE_DIR}/../../LICENSE"
  DESTINATION share/${PROJECT_NAME}
)
ament_environment_hooks("${ament_cmake_package_templates_ENVIRONMENT_HOOK_LIBRARY_PATH}")
ament_package()
