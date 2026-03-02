cmake_minimum_required(VERSION 3.5)
project(px_watch)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(OpenCV REQUIRED)

# include
include_directories(include)
include_directories(${OpenCV_INCLUDE_DIRS})

# executable
add_executable(px_watch_node src/px_watch_node.cpp)
ament_target_dependencies(px_watch_node rclcpp std_msgs)
target_link_libraries(px_watch_node ${OpenCV_LIBS})

# install
install(TARGETS px_watch_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

