cmake_minimum_required(VERSION 3.8)
project(nero_d435_assets)
find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf meshes launch config gazebo_classic gazebo mujoco isaac_sim isaac_lab previews
  licenses provenance validation tools archived_parts
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(FILES assembly_config.json assembly_input.json joint_metadata.json model.config preview.png
  README.md README.txt VALIDATION.md asset_manifest.json SHA256SUMS requirements-conversion.txt
  validate.py CMakeLists.txt package.xml 文件用途分类.csv
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS view_in_rviz.sh view_in_mujoco.sh DESTINATION share/${PROJECT_NAME})
ament_package()
