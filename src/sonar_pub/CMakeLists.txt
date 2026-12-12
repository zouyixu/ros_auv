cmake_minimum_required(VERSION 3.8)
project(sonar_pub)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sonar_interfaces REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

add_executable(sonar_pub src/sonar_publisher.cpp)

target_link_options(sonar_pub PRIVATE -no-pie)

target_include_directories(sonar_pub PRIVATE
${CMAKE_CURRENT_SOURCE_DIR}/include)

target_link_libraries(sonar_pub
  ${CMAKE_CURRENT_SOURCE_DIR}/lib/libM1200dSDK.a
  pthread)

ament_target_dependencies(sonar_pub
  rclcpp
  sonar_interfaces
)

install(TARGETS sonar_pub
  DESTINATION lib/${PROJECT_NAME}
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

ament_package()
