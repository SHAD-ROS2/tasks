cmake_minimum_required(VERSION 3.8)
project(elbow_lab)
find_package(ament_cmake REQUIRED)

install(DIRECTORY config description launch DESTINATION share/${PROJECT_NAME})
install(FILES ../mujoco/elbow.xml ../mujoco/policy.json ../mujoco/policy.py
        DESTINATION share/${PROJECT_NAME}/model)
install(PROGRAMS scripts/probe scripts/plot_runs DESTINATION lib/${PROJECT_NAME})
ament_package()
