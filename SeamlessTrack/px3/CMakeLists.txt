cmake_minimum_required(VERSION 3.8)
project(px3)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ========== 依存パッケージ ==========
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(custom_msgs REQUIRED)

# ========== 共有ライブラリ作成 ==========
add_library(px3_lib SHARED
  src/px3_servo_node.cpp
)

target_include_directories(px3_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_compile_features(px3_lib PUBLIC cxx_std_17)

ament_target_dependencies(px3_lib
  rclcpp
  std_msgs
  custom_msgs
)

# ========== ヘッダーのインストール ==========
install(
  DIRECTORY include/
  DESTINATION include
)

# ========== ライブラリのインストール + エクスポート ==========
install(
  TARGETS px3_lib
  EXPORT px3_libTargets
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

# ========== CMake Targets のエクスポート ==========
ament_export_targets(px3_libTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp std_msgs custom_msgs)

# ========== (オプション) スタンドアロン実行ファイル ==========
# px3を単独ノードとして起動したい場合は以下を有効化
# add_executable(px3_node src/px3_main.cpp)
# target_link_libraries(px3_node px3_lib)
# install(TARGETS px3_node DESTINATION lib/${PROJECT_NAME})

ament_package()
