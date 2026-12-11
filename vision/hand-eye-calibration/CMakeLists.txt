cmake_minimum_required(VERSION 3.16)
project(hand_eye_calibration VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

find_package(OpenCV 4 REQUIRED COMPONENTS core calib3d)

add_library(hand_eye_calibration STATIC src/hand_eye.cpp)
add_library(hand_eye_calibration::hand_eye_calibration ALIAS hand_eye_calibration)
set_target_properties(hand_eye_calibration PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(hand_eye_calibration PUBLIC cxx_std_17)
target_include_directories(hand_eye_calibration PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(hand_eye_calibration PUBLIC opencv_core PRIVATE opencv_calib3d)

option(HAND_EYE_CALIBRATION_BUILD_EXAMPLE "Build the offline example" OFF)
if(HAND_EYE_CALIBRATION_BUILD_EXAMPLE)
  add_executable(hand_eye_example examples/offline.cpp)
  target_link_libraries(hand_eye_example PRIVATE hand_eye_calibration::hand_eye_calibration)
endif()

set(package_dir ${CMAKE_INSTALL_LIBDIR}/cmake/hand_eye_calibration)
configure_package_config_file(
  cmake/hand_eye_calibration-config.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/hand_eye_calibration-config.cmake
  INSTALL_DESTINATION ${package_dir}
)
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/hand_eye_calibration-config-version.cmake
  COMPATIBILITY SameMinorVersion
)
install(TARGETS hand_eye_calibration EXPORT hand_eye_calibration-targets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(FILES LICENSE DESTINATION ${CMAKE_INSTALL_DATADIR}/licenses/hand_eye_calibration)
install(EXPORT hand_eye_calibration-targets
  NAMESPACE hand_eye_calibration:: DESTINATION ${package_dir}
)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/hand_eye_calibration-config.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/hand_eye_calibration-config-version.cmake
  DESTINATION ${package_dir}
)
