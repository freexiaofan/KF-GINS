cmake_minimum_required(VERSION 3.0.2)
project(kf_gins_ros)

# KF-GINS 本体是 C++14, 这里保持一致
# the KF-GINS sources are C++14, keep it consistent
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif ()

# 这个 package 放在 KF-GINS 仓库的子目录里, 直接复用上一级的算法源码,
# 不复制、不改动, 离线的 bin/KF-GINS 和这里编出来的节点用的是同一份滤波实现
# this package lives in a subdirectory of the KF-GINS repository and compiles the algorithm
# sources from the parent directory as-is, so the offline binary and this node share one filter
set(KFGINS_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

find_package(catkin REQUIRED COMPONENTS
        roscpp
        sensor_msgs
        nav_msgs
        geometry_msgs
        tf2
        tf2_ros)

# 配置文件解析要用 yaml-cpp。这里用系统的 (ROS 自己也链它), 不用 ThirdParty 里那份 0.7.0,
# 避免同一个进程里出现两份 yaml-cpp 符号
# yaml-cpp is needed to parse the config. Use the system one (ROS links it too) rather than the
# bundled 0.7.0, to avoid two copies of the yaml-cpp symbols in one process
find_package(yaml-cpp REQUIRED)

catkin_package(
        INCLUDE_DIRS
        CATKIN_DEPENDS roscpp sensor_msgs nav_msgs geometry_msgs tf2 tf2_ros)

include_directories(
        ${KFGINS_ROOT}/src
        ${KFGINS_ROOT}/ThirdParty/eigen-3.3.9
        ${catkin_INCLUDE_DIRS}
        ${YAML_CPP_INCLUDE_DIR})

add_executable(kf_gins_ros_node
        ${KFGINS_ROOT}/ros/src/kf_gins_ros.cpp
        ${KFGINS_ROOT}/src/kf-gins/gi_engine.cpp
        ${KFGINS_ROOT}/src/kf-gins/insmech.cpp)

target_link_libraries(kf_gins_ros_node
        ${catkin_LIBRARIES}
        ${YAML_CPP_LIBRARIES})

install(TARGETS kf_gins_ros_node
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
