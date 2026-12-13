cmake_minimum_required(VERSION 3.5)
project(falcon_ros2)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Threads REQUIRED)

find_path(NIFALCON_INCLUDE_DIR falcon/core/FalconDevice.h PATHS /usr/local/include /usr/include)
find_library(NIFALCON_LIBRARY nifalcon PATHS /usr/local/lib /usr/lib)
find_library(USB_LIBRARY usb-1.0)
if(NOT NIFALCON_INCLUDE_DIR OR NOT NIFALCON_LIBRARY)
  message(FATAL_ERROR "Khong tim thay libnifalcon. Hay build va 'sudo make install' libnifalcon truoc.")
endif()

add_executable(falcon_node src/falcon_node.cpp)
target_include_directories(falcon_node PRIVATE ${NIFALCON_INCLUDE_DIR})
target_link_libraries(falcon_node ${NIFALCON_LIBRARY} ${USB_LIBRARY} Threads::Threads)
ament_target_dependencies(falcon_node rclcpp geometry_msgs sensor_msgs std_msgs)

install(TARGETS falcon_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
