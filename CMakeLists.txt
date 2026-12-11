cmake_minimum_required(VERSION 3.8)
project(actuator_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# メッセージ（msg/）。同じパッケージのノードから使うので、typesupport のターゲットをリンクする
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ActuatorCommand.msg"
  "msg/ActuatorState.msg"
  "msg/CanFrame.msg"
  "msg/MotorCommand.msg"
  "msg/MotorState.msg"
  "msg/TrajectoryPoint.msg"
  DEPENDENCIES std_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

# ファームウェアと同じファイル（変更しない。ファームウェア側を変えたらコピーし直す）
#   include/actuator_controller/rbm_protocol.h      G474_robomas_controller/Core/Inc/
#   include/actuator_controller/ServoCanProtocol.h  iwashi1/Core/Inc/App/Comm/
#   include/actuator_controller/iwashi_host.h、src/iwashi_host.c  iwashi1/host/
add_library(iwashi_axes STATIC src/iwashi_axes.cpp src/iwashi_host.c)
target_include_directories(iwashi_axes PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/actuator_controller>)
target_compile_features(iwashi_axes PUBLIC cxx_std_17)

add_executable(actuator_controller_node src/actuator_controller_node.cpp)
target_compile_features(actuator_controller_node PRIVATE cxx_std_17)
ament_target_dependencies(actuator_controller_node
  rclcpp
  rclcpp_action
  rcl_interfaces
  std_msgs
  sensor_msgs
  std_srvs
  control_msgs
)
# 自分のメッセージ（このパッケージに実行ファイルを足すときも、この行が必要）
target_link_libraries(actuator_controller_node iwashi_axes "${cpp_typesupport_target}")

install(TARGETS actuator_controller_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS tools/sim_controller.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_rbm_codec test/test_rbm_codec.cpp)
  target_include_directories(test_rbm_codec PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_add_gtest(test_iwashi_axes test/test_iwashi_axes.cpp)
  target_link_libraries(test_iwashi_axes iwashi_axes)

  # the firmware's files are shared unmodified: do not lint them
  set(AMENT_LINT_AUTO_FILE_EXCLUDE
    include/actuator_controller/rbm_protocol.h
    include/actuator_controller/ServoCanProtocol.h
    include/actuator_controller/iwashi_host.h
    src/iwashi_host.c)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
