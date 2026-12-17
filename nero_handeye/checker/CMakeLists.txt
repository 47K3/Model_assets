cmake_minimum_required(VERSION 3.16)
project(nero_handeye_checker)

find_package(ament_cmake REQUIRED)
find_package(moveit_core REQUIRED)
find_package(geometric_shapes REQUIRED)
find_package(srdfdom REQUIRED)
find_package(urdfdom REQUIRED)

add_executable(scene_guard src/scene_guard.cpp)
target_compile_features(scene_guard PRIVATE cxx_std_17)
ament_target_dependencies(scene_guard moveit_core geometric_shapes srdfdom urdfdom)
install(TARGETS scene_guard DESTINATION lib/${PROJECT_NAME})

ament_package()
