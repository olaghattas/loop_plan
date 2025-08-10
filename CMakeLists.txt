cmake_minimum_required(VERSION 3.8)
project(loop_plan)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 14)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(pddl2cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)

generate_bt_header(bt_loop_actions
        pddl/loop_sequence_domain.pddl
)
# Generates bt_loop_actions.hpp

set(dependencies
        ament_index_cpp
        nav2_msgs
        rclcpp
        rclcpp_action
        geometry_msgs
)

add_executable(controller_node src/controller.cpp)
ament_target_dependencies(controller_node ${dependencies})
target_link_libraries(controller_node bt_loop_actions)

install(TARGETS controller_node
        RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch pddl
        DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(${dependencies})
ament_package()
