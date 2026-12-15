# Find just the g2o core and CSparse solver used by the pinned Humble TEB.
# Use one installation prefix (ROS overlay or system), not mixed libraries.
find_path(G2O_INCLUDE_DIR NAMES g2o/core/sparse_optimizer.h
  HINTS ${CMAKE_PREFIX_PATH} PATH_SUFFIXES include)
find_library(G2O_CORE_LIB NAMES g2o_core HINTS ${CMAKE_PREFIX_PATH} PATH_SUFFIXES lib)
find_library(G2O_STUFF_LIB NAMES g2o_stuff HINTS ${CMAKE_PREFIX_PATH} PATH_SUFFIXES lib)
find_library(G2O_SOLVER_CSPARSE_LIB NAMES g2o_solver_csparse HINTS ${CMAKE_PREFIX_PATH} PATH_SUFFIXES lib)
find_library(G2O_CSPARSE_EXTENSION_LIB NAMES g2o_csparse_extension HINTS ${CMAKE_PREFIX_PATH} PATH_SUFFIXES lib)
include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(G2O REQUIRED_VARS G2O_INCLUDE_DIR G2O_CORE_LIB
  G2O_STUFF_LIB G2O_SOLVER_CSPARSE_LIB G2O_CSPARSE_EXTENSION_LIB)
set(G2O_LIBRARIES ${G2O_SOLVER_CSPARSE_LIB} ${G2O_CSPARSE_EXTENSION_LIB}
  ${G2O_CORE_LIB} ${G2O_STUFF_LIB})
