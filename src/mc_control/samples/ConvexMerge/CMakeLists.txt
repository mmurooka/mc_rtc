#
# Copyright 2015-2021 CNRS-UM LIRMM, CNRS-AIST JRL
#

add_controller("convex_merge" "${CMAKE_CURRENT_SOURCE_DIR}/mc_convex_merge_controller.cpp" "${CMAKE_CURRENT_SOURCE_DIR}/mc_convex_merge_controller.h")
target_link_libraries(convex_merge PUBLIC mc_rtc_ros)

find_package(PkgConfig REQUIRED)
pkg_check_modules(eigen_conversions REQUIRED eigen_conversions)
target_link_directories(convex_merge PUBLIC ${eigen_conversions_LIBRARY_DIRS})
target_link_libraries(convex_merge PUBLIC mc_rtc_ros ${eigen_conversions_LIBRARIES})

install(FILES etc/ConvexMerge.yaml
  DESTINATION ${MC_CONTROLLER_RUNTIME_INSTALL_PREFIX}/etc/)
