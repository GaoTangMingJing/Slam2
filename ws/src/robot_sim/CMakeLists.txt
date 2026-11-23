cmake_minimum_required(VERSION 3.8)
project(robot_sim)
find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf launch config worlds models DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(PROGRAMS scripts/cmd_vel_watchdog.py scripts/check_sim.py scripts/check_steering.py scripts/spawn_parked_car.py scripts/parked_cars.py scripts/independent_ackermann.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/ackermann_actuation.py DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(robot_checks test TIMEOUT 60)
endif()
ament_package()
