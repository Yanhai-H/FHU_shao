cmake_minimum_required(VERSION 3.16)

find_package(yaml-cpp REQUIRED)

add_subdirectory(serial)

# =============================================================================
# 相机后端选择
# -----------------------------------------------------------------------------
# 本仓库有两个相机后端：
#   hikrobot   —— 海康机器人，库名 libMvCameraControl.so（名字独有，不会冲突）
#   mindvision —— 迈德威视，库名 libMVSDK.so
#
# 坑：大华 MVviewer 的 SDK 也叫 libMVSDK.so，安装时会同时做三件事：
#   1) 把 /opt/DahuaTech/MVviewer/lib 写进 /etc/ld.so.conf.d/MV_SDK.conf
#   2) 往 /usr/lib 放一个指过去的软链 /usr/lib/libMVSDK.so
#   3) 在 ~/.bashrc 里 export LD_LIBRARY_PATH=/opt/DahuaTech/MVviewer/lib:...
# 于是任何需要 libMVSDK.so 的程序都会加载到大华那份（没有 CameraSetAeState），
# 运行时报：symbol lookup error: undefined symbol: CameraSetAeState
#
# 因此默认只编海康：二进制的 DT_NEEDED 里根本不出现 libMVSDK.so，
# 大华怎么装都影响不到本工程。需要迈德威视时显式打开：
#   cmake -DSP_ENABLE_MINDVISION=ON ..
# =============================================================================
option(SP_ENABLE_MINDVISION "编译迈德威视(MindVision)相机后端" OFF)

# 创建目标 io
add_library(io STATIC 
    hikrobot/hikrobot.cpp    
    usbcamera/usbcamera.cpp  
    camera.cpp
    cboard.cpp
    dm_imu/dm_imu.cpp
    gimbal/gimbal.cpp
)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  set(SP_ARCH "amd64")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  set(SP_ARCH "arm64")
else()
  message(FATAL_ERROR "Unsupported architecture: ${CMAKE_HOST_SYSTEM_PROCESSOR}!")
endif()

# ---------------------------------------------------------------------------
# hikrobot
# ---------------------------------------------------------------------------
target_include_directories(io PUBLIC hikrobot/include)
set(HIK_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/hikrobot/lib/${SP_ARCH}")

# 必须优先用**系统安装**的海康 SDK：/opt/MVS/lib/64 里除 libMvCameraControl.so
# 还有 USB3 传输层插件 libMvUsb3vTL.so。仓库内 io/hikrobot/lib/amd64 只有那一个
# .so（md5 与 /opt/MVS 的完全一致），SDK 在自身目录找不到传输层就返回
# 0x80000006 (MV_E_RESOURCE)，表现为"相机永远打不开"。
# 这里用绝对路径链接：运行期由 ldconfig 解析到 /opt/MVS/lib/64，
# 也不会把 io/hikrobot/lib/amd64 写进 RPATH（那会重现上面的传输层问题）。
if(EXISTS "/opt/MVS/lib/64/libMvCameraControl.so")
  set(HIK_CAMERA_LIB "/opt/MVS/lib/64/libMvCameraControl.so")
  message(STATUS "hikrobot SDK: /opt/MVS/lib/64 (系统安装版，含 USB3 传输层)")
else()
  set(HIK_CAMERA_LIB "${HIK_SDK_DIR}/libMvCameraControl.so")
  message(WARNING
    "hikrobot SDK: 未找到 /opt/MVS/lib/64，改用仓库内副本。\n"
    "  该目录只有 libMvCameraControl.so，缺少 libMvUsb3vTL.so，\n"
    "  运行时需自行保证传输层库可被 SDK 找到，否则报 0x80000006。")
endif()

# ---------------------------------------------------------------------------
# mindvision（默认关闭，见文件头说明）
# ---------------------------------------------------------------------------
if(SP_ENABLE_MINDVISION)
  set(MV_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/mindvision/lib/${SP_ARCH}")
  target_sources(io PRIVATE mindvision/mindvision.cpp)
  target_include_directories(io PUBLIC mindvision/include)
  # PUBLIC 才会把 -L 传给最终可执行文件、写进 RPATH
  target_link_directories(io PUBLIC ${MV_SDK_DIR})
  target_compile_definitions(io PUBLIC SP_ENABLE_MINDVISION)
  message(STATUS "mindvision SDK: ${MV_SDK_DIR} (已启用)")
else()
  message(STATUS "mindvision SDK: 已禁用（海康专用构建，二进制不依赖 libMVSDK.so）")
endif()

set(SP_IO_LIBS ${HIK_CAMERA_LIB} usb-1.0 yaml-cpp serial)
if(SP_ENABLE_MINDVISION)
  list(APPEND SP_IO_LIBS MVSDK)
endif()
target_link_libraries(io ${SP_IO_LIBS})

################## 检查 ROS 环境 ##################
# 默认关闭。原因：本机 /opt/ros/humble 的 ament_cmake 缺 python 模块 ament_package，
# 只要 shell 里 source 过 /opt/ros/humble/setup.bash，find_package(ament_cmake)
# 就会抛 **CMake Error**（不是 warning），把整个 configure 打断：
#   ModuleNotFoundError: No module named 'ament_package'
# 而 ~/.bashrc 里默认就 source 了 humble，于是"什么都没改、重新 cmake 一下"
# 也会失败，非常难查。用开关兜住，需要 ROS 时显式打开：
#   cmake -DSP_ENABLE_ROS2=ON ..
option(SP_ENABLE_ROS2 "编译 ROS2 相关代码（需完整 ament/rclcpp/sp_msgs 环境）" OFF)

if(SP_ENABLE_ROS2)
  find_package(ament_cmake QUIET)
  find_package(rclcpp QUIET)
  find_package(std_msgs QUIET)
  find_package(rosidl_typesupport_cpp QUIET)
  find_package(sp_msgs QUIET)

  # 如果找不到 ROS 环境，则跳过 ROS 相关的部分
  if(NOT ament_cmake_FOUND OR NOT rclcpp_FOUND OR NOT std_msgs_FOUND OR NOT rosidl_typesupport_cpp_FOUND OR NOT sp_msgs_FOUND)
      message(WARNING "ROS2 not found, skipping ROS2 specific code.")
  else()
      message(STATUS "ROS2 environment found, compiling ROS2-related code.")

      # 添加 ROS2 相关的文件
      target_sources(io PRIVATE ros2/publish2nav.cpp ros2/ros2.cpp ros2/subscribe2nav.cpp)

      # 设置 ROS2 依赖
      include_directories(${std_msgs_INCLUDE_DIRS})
      ament_target_dependencies(io rclcpp std_msgs sp_msgs)
  endif()
else()
  message(STATUS "ROS2: 已禁用（SP_ENABLE_ROS2=OFF），跳过 sentry 等 ROS 版程序")
endif()
