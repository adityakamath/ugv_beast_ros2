cmake_minimum_required(VERSION 3.28)
project(beast_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_launch_args test/test_launch_args.py
    TIMEOUT 120
  )
  ament_add_pytest_test(test_laser test/test_laser.py
    TIMEOUT 60
  )
  ament_add_pytest_test(test_hardware_profile test/test_hardware_profile.py
    TIMEOUT 60
  )
  ament_add_pytest_test(test_namespacing test/test_namespacing.py
    TIMEOUT 120
  )
endif()

ament_package()
