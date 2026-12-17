cmake_minimum_required(VERSION 3.16)
project(haru27_bt LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)

install(DIRECTORY trees DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_deliver_front test/test_deliver_front.cpp)
  target_compile_features(test_deliver_front PRIVATE cxx_std_17)
  ament_target_dependencies(test_deliver_front behaviortree_cpp)
  add_test(NAME deliver_front
    COMMAND test_deliver_front "${CMAKE_CURRENT_SOURCE_DIR}/trees/deliver_front.xml")
endif()

ament_package()
