cmake_minimum_required(VERSION 3.8)
project(hw_px3)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(custom_msgs REQUIRED)

add_executable(hw_px3 src/main.cpp)
ament_target_dependencies(hw_px3 rclcpp std_msgs custom_msgs)
target_compile_features(hw_px3 PUBLIC cxx_std_17)

# ★追加：ヘッダ探索パス
target_include_directories(hw_px3 PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

install(TARGETS hw_px3
  DESTINATION lib/${PROJECT_NAME})

# ★追加：ヘッダをインストール
install(DIRECTORY include/
  DESTINATION include
)

ament_package()

