cmake_minimum_required(VERSION 3.28)
project(beast_mujoco)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  config
  models
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
