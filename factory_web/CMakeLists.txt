cmake_minimum_required(VERSION 3.8)
project(factory_web)

find_package(ament_cmake REQUIRED)
install(DIRECTORY launch www DESTINATION share/${PROJECT_NAME})
ament_package()
