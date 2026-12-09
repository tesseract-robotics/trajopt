cmake_minimum_required(VERSION 3.10.0)

# Extract package name and version
find_package(ros_industrial_cmake_boilerplate REQUIRED)
extract_package_metadata(pkg)
project(${pkg_extracted_name} VERSION ${pkg_extracted_version} LANGUAGES C CXX)

if(WIN32)
  set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)
endif()

find_package(OsqpEigen REQUIRED)
find_package(trajopt_ifopt REQUIRED)
find_package(trajopt_common REQUIRED)
find_package(ros_industrial_cmake_boilerplate REQUIRED)
find_package(tesseract REQUIRED COMPONENTS common visualization)
# PIQP's package version file only accepts an exact match, so check the minimum here
find_package(piqp QUIET)
if(piqp_FOUND AND piqp_VERSION VERSION_LESS 0.8.0)
  message(FATAL_ERROR "PIQP ${piqp_VERSION} found at ${piqp_DIR}, but trajopt requires PIQP 0.8.0 or newer. "
                      "Pass -DCMAKE_DISABLE_FIND_PACKAGE_piqp=ON to build without PIQP.")
endif()
if(piqp_FOUND)
  message(STATUS "PIQP found: building trajopt_sqp::PIQPSolver")
  set(PIQP_DEPENDENCY piqp)
  set(PIQP_HEADER_EXCLUDE)
else()
  message(STATUS "PIQP not found: trajopt_sqp::PIQPSolver is not built")
  set(PIQP_DEPENDENCY)
  set(PIQP_HEADER_EXCLUDE PATTERN "piqp_solver.h" EXCLUDE)
endif()

# Load variable for clang tidy args, compiler options and cxx version
trajopt_variables()

# ######################################################################################################################
# Build ##
# ######################################################################################################################

add_library(
  ${PROJECT_NAME}
  src/osqp_eigen_solver.cpp
  src/qp_size_mismatch_error.cpp
  src/ifopt_qp_problem.cpp
  src/trust_region_sqp_solver.cpp
  src/trajopt_qp_problem.cpp
  src/expressions.cpp
  src/types.cpp)
target_link_libraries(${PROJECT_NAME} PUBLIC trajopt::trajopt_ifopt tesseract::common OsqpEigen::OsqpEigen)
if(piqp_FOUND)
  target_sources(${PROJECT_NAME} PRIVATE src/piqp_solver.cpp)
  target_link_libraries(${PROJECT_NAME} PUBLIC piqp::piqp)
  target_compile_definitions(${PROJECT_NAME} PUBLIC TRAJOPT_SQP_HAS_PIQP)
endif()
target_include_directories(${PROJECT_NAME} PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                                                  $<INSTALL_INTERFACE:include>)
target_compile_options(${PROJECT_NAME} PRIVATE ${TRAJOPT_COMPILE_OPTIONS_PRIVATE})
target_compile_options(${PROJECT_NAME} PUBLIC ${TRAJOPT_COMPILE_OPTIONS_PUBLIC})
target_compile_definitions(${PROJECT_NAME} PRIVATE ${TRAJOPT_COMPILE_DEFINITIONS_PRIVATE})
target_compile_definitions(${PROJECT_NAME} PUBLIC ${TRAJOPT_COMPILE_DEFINITIONS_PUBLIC})
target_clang_tidy(${PROJECT_NAME} ENABLE ${TRAJOPT_ENABLE_CLANG_TIDY})
target_cxx_version(${PROJECT_NAME} PUBLIC VERSION ${TRAJOPT_CXX_VERSION})

add_library(
  ${PROJECT_NAME}_callbacks
  src/callbacks/cartesian_error_plotter.cpp
  src/callbacks/clear_plotter.cpp
  src/callbacks/collision_plotter.cpp
  src/callbacks/joint_state_plotter.cpp
  src/callbacks/wait_for_input.cpp)
target_include_directories(${PROJECT_NAME}_callbacks PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                                                            $<INSTALL_INTERFACE:include>)
target_link_libraries(
  ${PROJECT_NAME}_callbacks
  PUBLIC trajopt::trajopt_ifopt
         trajopt::trajopt_common
         tesseract::visualization
         tesseract::common
         osqp::osqp)
target_compile_options(${PROJECT_NAME}_callbacks PRIVATE ${TRAJOPT_COMPILE_OPTIONS_PRIVATE})
target_compile_options(${PROJECT_NAME}_callbacks PUBLIC ${TRAJOPT_COMPILE_OPTIONS_PUBLIC})
target_compile_definitions(${PROJECT_NAME}_callbacks PRIVATE ${TRAJOPT_COMPILE_DEFINITIONS_PRIVATE})
target_compile_definitions(${PROJECT_NAME}_callbacks PUBLIC ${TRAJOPT_COMPILE_DEFINITIONS_PUBLIC})
target_clang_tidy(${PROJECT_NAME}_callbacks ENABLE ${TRAJOPT_ENABLE_CLANG_TIDY})
target_cxx_version(${PROJECT_NAME}_callbacks PUBLIC VERSION ${TRAJOPT_CXX_VERSION})

# ######################################################################################################################
# Install ##
# ######################################################################################################################

configure_package(
  NAMESPACE trajopt
  TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_callbacks
  DEPENDENCIES
    OsqpEigen
    trajopt_ifopt
    trajopt_common
    "tesseract COMPONENTS common visualization"
    ${PIQP_DEPENDENCY})

# Mark cpp header files for installation
install(
  DIRECTORY include/${PROJECT_NAME}
  DESTINATION include
  FILES_MATCHING
  PATTERN "*.h"
  PATTERN "*.hpp"
  PATTERN ".svn" EXCLUDE ${PIQP_HEADER_EXCLUDE})

# ######################################################################################################################
# Testing ##
# ######################################################################################################################

if(TRAJOPT_ENABLE_TESTING)
  enable_testing()
  add_run_tests_target(ENABLE ${TRAJOPT_ENABLE_RUN_TESTING})
  add_subdirectory(test)
endif()

if(TRAJOPT_ENABLE_BENCHMARKING)
  add_subdirectory(test/benchmarks)
endif()

if(TRAJOPT_PACKAGE)
  if(piqp_FOUND)
    set(PIQP_PACKAGE_DEPENDENCY "${TRAJOPT_PACKAGE_PREFIX}piqp")
  endif()
  cpack(
    VERSION ${pkg_extracted_version} MAINTAINER <https://github.com/tesseract-robotics/trajopt>
    VENDOR "ROS-Industrial"
    DESCRIPTION ${pkg_extracted_description}
    PACKAGE_PREFIX ${TRAJOPT_PACKAGE_PREFIX}
    LINUX_DEPENDS
      "libeigen3-dev"
      "libboost-dev"
      "libspdlog-dev"
      "${TRAJOPT_PACKAGE_PREFIX}osqpeigen"
      "${TRAJOPT_PACKAGE_PREFIX}trajopt-ifopt"
      "${TRAJOPT_PACKAGE_PREFIX}trajopt-common"
      "${TESSERACT_PACKAGE_PREFIX}tesseract-common"
      "${TESSERACT_PACKAGE_PREFIX}tesseract-visualization"
      ${PIQP_PACKAGE_DEPENDENCY}
    WINDOWS_DEPENDS
      "Eigen3"
      "boost"
      "spdlog"
      "${TRAJOPT_PACKAGE_PREFIX}osqpeigen"
      "${TRAJOPT_PACKAGE_PREFIX}trajopt-ifopt"
      "${TRAJOPT_PACKAGE_PREFIX}trajopt-common"
      "${TESSERACT_PACKAGE_PREFIX}tesseract-common"
      "${TESSERACT_PACKAGE_PREFIX}tesseract-visualization"
      ${PIQP_PACKAGE_DEPENDENCY})
endif()
