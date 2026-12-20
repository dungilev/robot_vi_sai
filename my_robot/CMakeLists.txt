cmake_minimum_required(VERSION 3.8)
project(my_robot)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# 1. Cai dat Python module (my_robot)
ament_python_install_package(${PROJECT_NAME})

# 2. Cai dat cac ROS 2 executable nodes
install(PROGRAMS
  scripts/go_to_goal_node.py
  scripts/tracking_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# 3. Cai dat cong cu phan tich / trich xuat offline
install(PROGRAMS
  scripts/plot_results.py
  scripts/bag_to_csv.py
  scripts/compare_matlab_ros.py
  DESTINATION share/${PROJECT_NAME}/tools
)

# 4. Cai dat cac thu muc tai nguyen (launch, urdf, config, worlds, rviz)
install(
  DIRECTORY launch urdf config worlds rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_vs_matlab tests/test_vs_matlab.py)
endif()

ament_package()
