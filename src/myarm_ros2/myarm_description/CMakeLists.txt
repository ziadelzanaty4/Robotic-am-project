
cmake_minimum_required(VERSION 3.8)
project(myarm_description)

find_package(ament_cmake REQUIRED)

# Install package directories
foreach(dir launch meshes urdf config)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${dir}")
    install(
      DIRECTORY "${dir}/"
      DESTINATION "share/${PROJECT_NAME}/${dir}"
    )
  endif()
endforeach()

ament_package()
