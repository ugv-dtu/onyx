cmake_minimum_required(VERSION 3.8)
project(simulation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-msgs10 REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-transport13 REQUIRED)

add_library(water_physics SHARED
  src/plugins/water_physics.cpp
)
target_compile_features(water_physics PUBLIC cxx_std_17)
target_include_directories(water_physics PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(water_physics PRIVATE
  gz-sim8::gz-sim8
  gz-plugin2::register
)

add_library(sliding_door_controller SHARED
  src/plugins/sliding_door_controller.cpp
)
target_compile_features(sliding_door_controller PUBLIC cxx_std_17)
target_link_libraries(sliding_door_controller PRIVATE
  gz-sim8::gz-sim8
  gz-plugin2::register
  gz-msgs10::gz-msgs10
  gz-transport13::gz-transport13
)

ament_python_install_package(${PROJECT_NAME})

install(
  TARGETS water_physics sliding_door_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  DIRECTORY include/
  DESTINATION include
)
install(
  DIRECTORY launch models rviz worlds
  DESTINATION share/${PROJECT_NAME}
)
install(
  PROGRAMS scripts/onyx_gps_visualizer
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_include_directories(include)
ament_export_libraries(water_physics)
ament_package()
