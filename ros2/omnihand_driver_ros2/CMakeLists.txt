cmake_minimum_required(VERSION 3.16)
project(omnihand_driver_ros2 LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(THIS_PACKAGE_INCLUDE_DEPENDS
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${dependency} REQUIRED)
endforeach()

set(OMNIHAND_SDK_DIR ${PROJECT_SOURCE_DIR}/Omnihand-2025-SDK)

# Packaging change: the pinned kinematics subset is distributed with this package.
if(NOT EXISTS "${OMNIHAND_SDK_DIR}/src/kinematics_solver/kinematics_solver.cc")
  message(FATAL_ERROR "Missing pinned OmniHand kinematics source; use the complete source package.")
endif()

add_library(${PROJECT_NAME} SHARED
  src/omnihand_canfd_hardware.cpp
  ${OMNIHAND_SDK_DIR}/src/kinematics_solver/kinematics_solver.cc
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${OMNIHAND_SDK_DIR}/src>
  $<BUILD_INTERFACE:${OMNIHAND_SDK_DIR}/src/kinematics_solver>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME} PUBLIC ${THIS_PACKAGE_INCLUDE_DEPENDS})
target_compile_definitions(${PROJECT_NAME} PRIVATE OMNIHAND_DRIVER_ROS2_BUILDING_DLL)

pluginlib_export_plugin_description_file(hardware_interface omnihand_driver_ros2.xml)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY examples/ DESTINATION share/${PROJECT_NAME}/examples)
install(FILES README.md LICENSE omnihand_driver_ros2.xml DESTINATION share/${PROJECT_NAME})
install(FILES ${OMNIHAND_SDK_DIR}/LICENSE DESTINATION share/${PROJECT_NAME}/licenses RENAME MulanPSL-2.0.txt)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
