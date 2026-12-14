cmake_minimum_required(VERSION 3.22)
project(inspire_hand_description)
find_package(ament_cmake REQUIRED)

include(cmake/inspire_dfq_urdf.cmake)
inspire_dfq_urdf("${CMAKE_CURRENT_SOURCE_DIR}/urdf/rh56dfx_left.urdf" urdf/rh56dfx_left.urdf L)
inspire_dfq_urdf("${CMAKE_CURRENT_SOURCE_DIR}/urdf/rh56dfx_right.urdf" urdf/rh56dfx_right.urdf R)

install(DIRECTORY meshes DESTINATION share/${PROJECT_NAME})
install(FILES cmake/scale_dfq_hand_mass.py DESTINATION share/${PROJECT_NAME}/cmake)
install(FILES LICENSE NOTICE.md DESTINATION share/${PROJECT_NAME})
ament_package(CONFIG_EXTRAS "cmake/inspire_dfq_urdf.cmake")
