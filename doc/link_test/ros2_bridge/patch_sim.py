#!/usr/bin/env python3
"""Apply the ROS2-bridge CMake edits to the scratch copy /tmp/sim (never the real repo)."""
import re
import sys

ROOT = "/tmp/sim"

# ---------- io/CMakeLists.txt ----------
p = ROOT + "/io/CMakeLists.txt"
s = open(p, encoding="utf-8").read()

new_io_block = """################## ROS 2（自瞄 <-> 下位机）##################
find_package(ament_cmake QUIET)
find_package(rclcpp QUIET)
find_package(std_msgs QUIET)
find_package(sensor_msgs QUIET)
find_package(example_interfaces QUIET)
find_package(rosidl_typesupport_cpp QUIET)
find_package(sp_msgs QUIET)

# (1) RosGimbal 只需要 rclcpp/sensor_msgs/example_interfaces
if(ament_cmake_FOUND AND rclcpp_FOUND AND std_msgs_FOUND AND sensor_msgs_FOUND
   AND example_interfaces_FOUND AND rosidl_typesupport_cpp_FOUND)
    message(STATUS "ROS2 found: building io/ros_gimbal.cpp")
    target_sources(io PRIVATE ros_gimbal.cpp)
    ament_target_dependencies(io rclcpp std_msgs sensor_msgs example_interfaces)
else()
    message(WARNING "ROS2 (rclcpp/sensor_msgs) not found, skipping ros_gimbal.")
endif()

# (2) 导航侧旧代码依赖 sp_msgs
if(rclcpp_FOUND AND sp_msgs_FOUND)
    message(STATUS "sp_msgs found: building io/ros2/*")
    target_sources(io PRIVATE ros2/publish2nav.cpp ros2/ros2.cpp ros2/subscribe2nav.cpp)
    include_directories(${std_msgs_INCLUDE_DIRS})
    ament_target_dependencies(io rclcpp std_msgs sp_msgs)
endif()
"""

start = s.index("# 如果找不到 ROS 环境")
end = s.index("endif()", s.index("ament_target_dependencies(io rclcpp std_msgs sp_msgs)")) + len("endif()")
s = s[:start] + new_io_block + s[end:]
open(p, "w", encoding="utf-8").write(s)
print("patched", p)

# ---------- top-level CMakeLists.txt ----------
p = ROOT + "/CMakeLists.txt"
s = open(p, encoding="utf-8").read()

old_cond = "if(ament_cmake_FOUND AND rclcpp_FOUND AND std_msgs_FOUND AND rosidl_typesupport_cpp_FOUND AND sp_msgs_FOUND)"
new_cond = "if(ament_cmake_FOUND AND rclcpp_FOUND AND std_msgs_FOUND AND rosidl_typesupport_cpp_FOUND)"
assert old_cond in s, "top-level ROS gate not found"
s = s.replace(old_cond, new_cond)

anchor = "    target_link_libraries(sentry_multithread ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim omniperception tools io)"
assert anchor in s, "sentry_multithread link line not found"
s = s.replace(
    anchor,
    anchor
    + "\n    add_executable(ros_gimbal_test tests/ros_gimbal_test.cpp)"
    + "\n    target_link_libraries(ros_gimbal_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)",
)

open(p, "w", encoding="utf-8").write(s)
print("patched", p)
