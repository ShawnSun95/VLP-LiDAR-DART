cmake_minimum_required(VERSION 3.8)
project(vlp_serial)
find_package(ament_cmake REQUIRED)
install(PROGRAMS ../../script/real_time_main.py
  DESTINATION lib/${PROJECT_NAME} RENAME vlp_serial_node)
install(FILES ../../script/utils.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS ../../script/plot_vlp_trajectory.py
  DESTINATION lib/${PROJECT_NAME} RENAME vlp_trajectory_plot)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES ../../config/VLP_parameter.yaml DESTINATION share/${PROJECT_NAME}/config)
ament_package()
