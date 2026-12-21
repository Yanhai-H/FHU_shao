# check/ 下的硬件自检小工具
#   check_fire_test           开火链路测试（29B 云台帧，mode=1/2 周期切换）
#   check_gimbal_response_test 云台响应测试（正弦/阶跃指令 + 上行姿态对比）
# 依赖根目录 CMakeLists.txt 里已定义的 OpenCV / fmt / yaml-cpp / tools / io

add_executable(check_fire_test fire_test.cpp)
target_link_libraries(check_fire_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)

add_executable(check_gimbal_response_test gimbal_response_test.cpp)
target_link_libraries(check_gimbal_response_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)
