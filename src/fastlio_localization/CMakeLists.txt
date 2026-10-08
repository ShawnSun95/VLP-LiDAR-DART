cmake_minimum_required(VERSION 3.20)
project(fastlio_localization VERSION 0.2.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(Ceres 2.1 REQUIRED)

add_executable(optimize_pose_graph src/optimize_pose_graph.cpp)
target_compile_features(optimize_pose_graph PRIVATE cxx_std_17)
target_compile_options(optimize_pose_graph PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(optimize_pose_graph PRIVATE Ceres::ceres)
install(TARGETS optimize_pose_graph DESTINATION lib/${PROJECT_NAME})

ament_python_install_package(${PROJECT_NAME})
function(python_entrypoint name module)
  set(ENTRY_MODULE "${module}")
  configure_file(cmake/python_entrypoint.in entrypoints/${name} @ONLY)
  file(CHMOD ${CMAKE_CURRENT_BINARY_DIR}/entrypoints/${name}
    PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ GROUP_EXECUTE WORLD_READ WORLD_EXECUTE)
  install(PROGRAMS ${CMAKE_CURRENT_BINARY_DIR}/entrypoints/${name}
    DESTINATION lib/${PROJECT_NAME})
endfunction()
python_entrypoint(build_fixed_map build_map)
python_entrypoint(localize_fixed_map localizer)
python_entrypoint(audit_fixed_map_sessions audit_sessions)
python_entrypoint(offline_loop_closure offline_loop_closure)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_test(NAME fixed_map_registration COMMAND ${Python3_EXECUTABLE} -m unittest discover
    -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_fixed_map_localization.py)
  add_test(NAME offline_loop_closure COMMAND ${Python3_EXECUTABLE} -m unittest discover
    -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p test_offline_loop_closure.py)
  set_tests_properties(fixed_map_registration offline_loop_closure PROPERTIES
    ENVIRONMENT "OPENBLAS_NUM_THREADS=1;OMP_NUM_THREADS=1;FASTLIO_POSE_GRAPH_OPTIMIZER=$<TARGET_FILE:optimize_pose_graph>")
endif()
ament_package()
