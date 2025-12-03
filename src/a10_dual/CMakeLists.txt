cmake_minimum_required(VERSION 3.12)

project(a10_dual)

# === 编译选项 ===
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)   # 🔑 生成 compile_commands.json 给 VSCode 用

# === ROS2 依赖 ===
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# === aris 依赖 ===
# 通过 CMAKE_PREFIX_PATH 查找，不要硬编码路径
# 使用: colcon build --cmake-args -DCMAKE_PREFIX_PATH=/usr/aris/aris-2.3.10.240826
if(UNIX)
  add_definitions(-DUNIX)
  find_package(aris REQUIRED)
elseif(WIN32)
  find_package(aris REQUIRED)
endif()

include_directories(${aris_INCLUDE_DIRS})

# === 源文件 ===
set(SOURCES
  src/main.cpp
  src/aris_node.cpp
  src/basic_cmd.cpp
  src/action_chunk_moving.cpp
  src/gravcomp.cpp
  src/force_cmd.cpp
  src/t_curve.cpp
  src/movel.cpp
  src/x7_tcp_client.cpp
  src/a10_tcp_client.cpp
)

add_executable(${PROJECT_NAME} ${SOURCES})

# === 编译特性 ===
target_compile_features(${PROJECT_NAME} PUBLIC c_std_99 cxx_std_17)

# === 链接库 ===
if(UNIX)
  target_link_libraries(${PROJECT_NAME} ${aris_LIBRARIES} atomic)
elseif(WIN32)
  target_link_libraries(${PROJECT_NAME} ${aris_LIBRARIES})

  # 自动拷贝 DLL
  add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy
      "${aris_DIR}/../../../lib/${CMAKE_BUILD_TYPE}/aris_lib.dll"
      $<TARGET_FILE_DIR:${PROJECT_NAME}>
  )
endif()

# === ROS2 包依赖 ===
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  std_msgs
  sensor_msgs
)

# === 安装规则 ===
install(TARGETS ${PROJECT_NAME}
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY xml
  DESTINATION share/${PROJECT_NAME})

# === 测试 ===
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

message(STATUS "aris include dirs: ${aris_INCLUDE_DIRS}")


ament_package()
