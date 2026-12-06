

cmake_minimum_required(VERSION 3.8)
project(identify)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake_auto REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
ament_auto_find_build_dependencies ()

# ament_auto_add_executable(${EXEC_NAME} 
#     src/get_photo_node.cpp
#     src/identify_algorithm.cpp

# )
ament_auto_add_library(identify_component SHARED
    src/get_photo_node.cpp
)

target_link_libraries(identify_component
    ${OpenCV_LIBS}
    opencv_aruco 
)

rclcpp_components_register_node(
    identify_component
    PLUGIN "identify::GetPhotoNode"
    EXECUTABLE get_photo
)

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

ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE
  ../../config
)