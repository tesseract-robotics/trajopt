cmake_minimum_required(VERSION 3.10.0)

# Extract package name and version
find_package(ros_industrial_cmake_boilerplate REQUIRED)
extract_package_metadata(pkg)
project(${pkg_extracted_name} VERSION ${pkg_extracted_version} LANGUAGES CXX)

if(WIN32)
  set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)
endif()

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake/")

set(SOLVER_HEADER_EXCLUDES)
find_package(GUROBI QUIET)
find_package(osqp QUIET)
if(osqp_FOUND)
  set(TRAJOPT_SCO_HAS_OSQP ON)
else()
  set(TRAJOPT_SCO_HAS_OSQP OFF)
  list(
    APPEND
    SOLVER_HEADER_EXCLUDES
    PATTERN
    "osqp_interface.hpp"
    EXCLUDE)
endif()
# PIQP's package version file only accepts an exact match, so check the minimum here
find_package(piqp QUIET)
if(piqp_FOUND AND piqp_VERSION VERSION_LESS 0.8.0)
  message(FATAL_ERROR "PIQP ${piqp_VERSION} found at ${piqp_DIR}, but trajopt requires PIQP 0.8.0 or newer. "
                      "Pass -DCMAKE_DISABLE_FIND_PACKAGE_piqp=ON to build without PIQP.")
endif()
if(piqp_FOUND)
  set(TRAJOPT_SCO_HAS_PIQP ON)
  message(STATUS "PIQP found: building sco::PIQPModel")
else()
  set(TRAJOPT_SCO_HAS_PIQP OFF)
  list(
    APPEND
    SOLVER_HEADER_EXCLUDES
    PATTERN
    "piqp_interface.hpp"
    EXCLUDE)
  message(STATUS "PIQP not found: sco::PIQPModel is not built")
endif()
find_package(Eigen3 REQUIRED)
find_package(trajopt_common REQUIRED)
find_package(tesseract REQUIRED COMPONENTS common)
if(NOT TARGET JsonCpp::JsonCpp)
  find_package(jsoncpp REQUIRED)
elseif(NOT TARGET jsoncpp_lib)
  add_library(jsoncpp_lib ALIAS JsonCpp::JsonCpp)
endif()
find_package(ros_industrial_cmake_boilerplate REQUIRED)
find_package(Boost REQUIRED)
find_package(OpenMP REQUIRED)

# qpOASES
option(TRAJOPT_BUILD_qpOASES "Build qpOASES components" ON)
if(TRAJOPT_BUILD_qpOASES)
  find_package(qpOASES QUIET)
endif()

# Load variable for clang tidy args, compiler options and cxx version
trajopt_variables()

set(SCO_SOURCE_FILES
    src/solver_interface.cpp
    src/solver_utils.cpp
    src/modeling.cpp
    src/expr_ops.cpp
    src/expr_vec_ops.cpp
    src/optimizers.cpp
    src/modeling_utils.cpp
    src/num_diff.cpp)

if(GUROBI_FOUND)
  list(APPEND SCO_SOURCE_FILES src/gurobi_interface.cpp)
endif(GUROBI_FOUND)

if(osqp_FOUND)
  list(APPEND SCO_SOURCE_FILES src/osqp_interface.cpp)
endif()

if(qpOASES_FOUND AND TRAJOPT_BUILD_qpOASES)
  list(APPEND SCO_SOURCE_FILES src/qpoases_interface.cpp)
endif()

if(piqp_FOUND)
  list(APPEND SCO_SOURCE_FILES src/piqp_interface.cpp)
endif()

add_library(${PROJECT_NAME} ${SCO_SOURCE_FILES})
if(GUROBI_FOUND)
  target_link_libraries(${PROJECT_NAME} PRIVATE ${GUROBI_LIBRARIES})
  target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE ${GUROBI_INCLUDE_DIRS})
  target_compile_definitions(${PROJECT_NAME} PRIVATE HAVE_GUROBI=ON)
endif()
if(osqp_FOUND)
  target_link_libraries(${PROJECT_NAME} PUBLIC osqp::osqp)
  target_compile_definitions(${PROJECT_NAME} PRIVATE HAVE_OSQP=ON)
endif()
if(qpOASES_FOUND AND TRAJOPT_BUILD_qpOASES)
  target_link_libraries(${PROJECT_NAME} PRIVATE ${qpOASES_LIBRARIES})
  target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE ${qpOASES_INCLUDE_DIRS})
  target_compile_definitions(${PROJECT_NAME} PRIVATE HAVE_QPOASES=ON)
endif()
if(piqp_FOUND)
  target_link_libraries(${PROJECT_NAME} PUBLIC piqp::piqp)
  target_compile_definitions(${PROJECT_NAME} PUBLIC TRAJOPT_SCO_HAS_PIQP)
endif()

target_link_libraries(
  ${PROJECT_NAME}
  PUBLIC trajopt::trajopt_common
         tesseract::common
         Boost::boost
         Eigen3::Eigen
         ${CMAKE_DL_LIBS}
         jsoncpp_lib
         OpenMP::OpenMP_CXX)
target_compile_options(${PROJECT_NAME} PRIVATE ${TRAJOPT_COMPILE_OPTIONS_PRIVATE})
target_compile_options(${PROJECT_NAME} PUBLIC ${TRAJOPT_COMPILE_OPTIONS_PUBLIC})
target_compile_definitions(${PROJECT_NAME} PRIVATE ${TRAJOPT_COMPILE_DEFINITIONS_PRIVATE})
target_compile_definitions(${PROJECT_NAME} PUBLIC ${TRAJOPT_COMPILE_DEFINITIONS_PUBLIC})
target_cxx_version(${PROJECT_NAME} PUBLIC VERSION ${TRAJOPT_CXX_VERSION})
target_clang_tidy(${PROJECT_NAME} ENABLE ${TRAJOPT_ENABLE_CLANG_TIDY})
target_include_directories(${PROJECT_NAME} PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
                                                  "$<INSTALL_INTERFACE:include>")

configure_package(NAMESPACE trajopt TARGETS ${PROJECT_NAME})

# Mark cpp header files for installation
install(
  DIRECTORY include/${PROJECT_NAME}
  DESTINATION include
  FILES_MATCHING
  PATTERN "*.h"
  PATTERN "*.hpp"
  PATTERN ".svn" EXCLUDE ${SOLVER_HEADER_EXCLUDES})

install(FILES cmake/FindGUROBI.cmake cmake/FindqpOASES.cmake DESTINATION lib/cmake/${PROJECT_NAME})

if(TRAJOPT_ENABLE_TESTING)
  enable_testing()
  add_run_tests_target(ENABLE ${TRAJOPT_ENABLE_RUN_TESTING})

  add_subdirectory(test)
endif()

if(TRAJOPT_PACKAGE)
  set(LINUX_DEPENDS
      "libeigen3-dev"
      "libboost-dev"
      "libjsoncpp-dev"
      "${TRAJOPT_PACKAGE_PREFIX}trajopt-common")
  set(WINDOWS_DEPENDS
      "Eigen3"
      "boost"
      "jsoncpp"
      "${TRAJOPT_PACKAGE_PREFIX}trajopt-common")

  if(GUROBI_FOUND)
    # TODO
  endif()

  if(osqp_FOUND)
    list(APPEND LINUX_DEPENDS "${TRAJOPT_PACKAGE_PREFIX}osqp")
    list(APPEND WINDOWS_DEPENDS "${TRAJOPT_PACKAGE_PREFIX}osqp")
  endif()

  if(qpOASES_FOUND AND TRAJOPT_BUILD_qpOASES)
    # TODO
  endif()

  if(piqp_FOUND)
    list(APPEND LINUX_DEPENDS "${TRAJOPT_PACKAGE_PREFIX}piqp")
    list(APPEND WINDOWS_DEPENDS "${TRAJOPT_PACKAGE_PREFIX}piqp")
  endif()

  cpack(
    VERSION ${pkg_extracted_version} MAINTAINER <https://github.com/tesseract-robotics/trajopt>
    VENDOR "ROS-Industrial"
    DESCRIPTION ${pkg_extracted_description}
    LICENSE_FILE ""
    README_FILE ${CMAKE_CURRENT_LIST_DIR}/../README.md
    PACKAGE_PREFIX ${TRAJOPT_PACKAGE_PREFIX}
    LINUX_DEPENDS ${LINUX_DEPENDS}
    WINDOWS_DEPENDS ${WINDOWS_DEPENDS})
endif()
