cmake_minimum_required(VERSION 3.15)
project(UniGNCCore VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

add_library(UniGNCCore INTERFACE)
add_library(UniGNC::Core ALIAS UniGNCCore)
set_target_properties(UniGNCCore PROPERTIES EXPORT_NAME Core)
target_compile_features(UniGNCCore INTERFACE cxx_std_17)
target_include_directories(UniGNCCore INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)

install(TARGETS UniGNCCore EXPORT UniGNCCoreTargets)
install(DIRECTORY src/UniGNC DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(FILES LICENSE DESTINATION ${CMAKE_INSTALL_DATADIR}/UniGNCCore)
install(EXPORT UniGNCCoreTargets FILE UniGNCCoreConfig.cmake NAMESPACE UniGNC::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/UniGNCCore)
