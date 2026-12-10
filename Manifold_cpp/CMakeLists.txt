cmake_minimum_required(VERSION 3.16.3)
project(manifold_test) #The name of your choice for the project comes here

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
option(MANIFOLD_BUILD_LEGACY_APP "Build legacy manifold_test executable" OFF)

find_package(Eigen3 REQUIRED)
find_package(voxblox QUIET)
include_directories(${EIGEN3_INCLUDE_DIRS})
add_subdirectory(manifold)
add_subdirectory(point_cloud_data_loader)
add_subdirectory(monte_carlo)
add_subdirectory(experiment_manager)
add_subdirectory(trajectory_optimization_on_manifold)

# Workspace-local standalone Voxblox fallback.  The original ROS/catkin
# workspace is not available on the current machine, but trajectory ESDF
# filtering only needs the Voxblox core map reader.
get_filename_component(FOV_WS_ROOT "${CMAKE_SOURCE_DIR}/../.." ABSOLUTE)
set(VOXBLOX_STANDALONE_INCLUDE_DIRS
  ${FOV_WS_ROOT}/voxblox_standalone_src/voxblox/include
  ${FOV_WS_ROOT}/minkindr_standalone_src/minkindr/include
  ${FOV_WS_ROOT}/voxblox_standalone_build/generated
)
set(VOXBLOX_STANDALONE_LIB
  ${FOV_WS_ROOT}/voxblox_standalone_build/libvoxblox_standalone.so
)
set(VOXBLOX_STANDALONE_AVAILABLE FALSE)
if(EXISTS "${FOV_WS_ROOT}/voxblox_standalone_src/voxblox/include/voxblox/core/esdf_map.h"
   AND EXISTS "${VOXBLOX_STANDALONE_LIB}")
  set(VOXBLOX_STANDALONE_AVAILABLE TRUE)
endif()

# Build the FIF visibility reader from the adjacent, pinned checkout.
set(ACT_MAP_EMBEDDED_ROOT "${FOV_WS_ROOT}/my_FIF-perception-aware-planning"
    CACHE PATH "FIF source checkout")
if(EXISTS "${ACT_MAP_EMBEDDED_ROOT}/act_map/include/act_map/visibility_checker.h")
  find_package(Protobuf REQUIRED)
  find_package(OpenCV REQUIRED COMPONENTS core)
  find_path(FOV_MINKINDR_INCLUDE_DIR kindr/minimal/quat-transformation.h
    HINTS "${FOV_WS_ROOT}/../fov/FIF_ws/src/minkindr/minkindr/include"
          "${FOV_WS_ROOT}/minkindr_standalone_src/minkindr/include")
  find_path(FOV_GLOG_INCLUDE_DIR glog/logging.h)
  find_library(FOV_GLOG_LIBRARY NAMES glog)
  find_library(FOV_GFLAGS_LIBRARY NAMES gflags)
  if(NOT FOV_MINKINDR_INCLUDE_DIR OR NOT FOV_GLOG_INCLUDE_DIR
     OR NOT FOV_GLOG_LIBRARY OR NOT FOV_GFLAGS_LIBRARY)
    message(FATAL_ERROR "The FIF depth-map reader requires minkindr, glog and gflags")
  endif()
  protobuf_generate_cpp(ACT_MAP_PROTO_SRCS ACT_MAP_PROTO_HDRS
    ${ACT_MAP_EMBEDDED_ROOT}/act_map/proto/voxblox/Block_act_map.proto
    ${ACT_MAP_EMBEDDED_ROOT}/act_map/proto/voxblox/Layer_act_map.proto
  )
  file(GLOB ACT_MAP_VOXBLOX_SRCS
    ${ACT_MAP_EMBEDDED_ROOT}/act_map/src/voxblox/*.cc
  )
  add_library(fov_act_map_depthmap STATIC
    ${ACT_MAP_PROTO_SRCS}
    ${ACT_MAP_EMBEDDED_ROOT}/act_map/src/blocks_serialization.cpp
    ${ACT_MAP_EMBEDDED_ROOT}/act_map/src/conversion.cpp
    ${ACT_MAP_EMBEDDED_ROOT}/act_map/src/depth_voxel.cpp
    ${ACT_MAP_EMBEDDED_ROOT}/act_map/src/depth_map.cpp
    ${ACT_MAP_EMBEDDED_ROOT}/act_map/src/quadratic_factor_voxel.cpp
    ${ACT_MAP_EMBEDDED_ROOT}/act_map/src/sampler.cpp
    ${ACT_MAP_EMBEDDED_ROOT}/act_map/src/visibility_checker.cpp
    ${ACT_MAP_EMBEDDED_ROOT}/act_map/src/voxblox_utils.cpp
    ${ACT_MAP_EMBEDDED_ROOT}/third_party/rpg_common/src/fs.cpp
    ${ACT_MAP_EMBEDDED_ROOT}/third_party/rpg_vi_utils/src/cam_min.cpp
    ${ACT_MAP_EMBEDDED_ROOT}/third_party/rpg_vi_utils/src/common_utils.cpp
    ${ACT_MAP_EMBEDDED_ROOT}/third_party/rpg_vi_utils/src/map.cpp
    ${ACT_MAP_VOXBLOX_SRCS}
  )
  target_include_directories(fov_act_map_depthmap PUBLIC
    ${ACT_MAP_EMBEDDED_ROOT}/act_map/include
    ${ACT_MAP_EMBEDDED_ROOT}/third_party/rpg_common/include
    ${ACT_MAP_EMBEDDED_ROOT}/third_party/rpg_vi_utils/include
    ${FOV_MINKINDR_INCLUDE_DIR}
    ${FOV_GLOG_INCLUDE_DIR}
    ${CMAKE_CURRENT_BINARY_DIR}
    ${OpenCV_INCLUDE_DIRS}
    ${Protobuf_INCLUDE_DIRS}
  )
  target_link_libraries(fov_act_map_depthmap PUBLIC
    Eigen3::Eigen
    ${OpenCV_LIBS}
    ${Protobuf_LIBRARIES}
    ${FOV_GLOG_LIBRARY}
    ${FOV_GFLAGS_LIBRARY}
  )
  message(STATUS "Building the FIF source depth-map reader")
endif()



#add manifold executable
if(MANIFOLD_BUILD_LEGACY_APP)
  add_executable(${PROJECT_NAME} "manifold_test.cpp") #The name of the cpp file and its path can vary
  target_include_directories(${PROJECT_NAME}
     PRIVATE manifold point_cloud_data_loader monte_carlo experiment_manager
  )
  target_link_directories (${PROJECT_NAME}
   PRIVATE manifold point_cloud_data_loader experiment_manager
  )
  target_link_libraries(${PROJECT_NAME}
     Eigen3::Eigen manifold cloud_loader montecarlo e_manager
     )
endif()




#add trajectory optimizer executable


add_executable(${PROJECT_NAME}_trajectory "trajectory_test.cpp") #The name of the cpp file and its path can vary
target_include_directories(${PROJECT_NAME}_trajectory
   PRIVATE point_cloud_data_loader trajectory_optimization_on_manifold  monte_carlo experiment_manager manifold
)
target_link_directories (${PROJECT_NAME}_trajectory
 PRIVATE point_cloud_data_loader trajectory_optimization_on_manifold experiment_manager manifold 
)
target_link_libraries(${PROJECT_NAME}_trajectory
   Eigen3::Eigen manifold cloud_loader trajectory_optimizer e_manager montecarlo
   )

if(voxblox_FOUND)
  target_include_directories(${PROJECT_NAME}_trajectory PRIVATE ${voxblox_INCLUDE_DIRS})
  target_compile_definitions(${PROJECT_NAME}_trajectory PRIVATE FOV_HAVE_VOXBLOX=1)
  target_link_libraries(${PROJECT_NAME}_trajectory ${voxblox_LIBRARIES})
  message(STATUS "Voxblox found - ESDF occlusion filtering enabled")
elseif(VOXBLOX_STANDALONE_AVAILABLE)
  find_package(Protobuf REQUIRED)
  find_library(FOV_GLOG_LIBRARY NAMES glog)
  find_library(FOV_GFLAGS_LIBRARY NAMES gflags)
  target_include_directories(${PROJECT_NAME}_trajectory PRIVATE ${VOXBLOX_STANDALONE_INCLUDE_DIRS})
  target_compile_definitions(${PROJECT_NAME}_trajectory PRIVATE
    FOV_HAVE_VOXBLOX=1)
  target_link_libraries(${PROJECT_NAME}_trajectory
    ${VOXBLOX_STANDALONE_LIB}
    ${FOV_GLOG_LIBRARY}
    ${FOV_GFLAGS_LIBRARY}
    ${Protobuf_LIBRARIES})
  set_target_properties(${PROJECT_NAME}_trajectory PROPERTIES
    BUILD_RPATH "${FOV_WS_ROOT}/voxblox_standalone_build")
  message(STATUS "Using workspace standalone Voxblox - ESDF occlusion filtering enabled")
else()
  message(STATUS "Voxblox not found - ESDF occlusion filtering will be disabled")
endif()

if(TARGET fov_act_map_depthmap)
  target_compile_definitions(${PROJECT_NAME}_trajectory PRIVATE FOV_HAVE_ACT_MAP_DEPTHMAP=1)
  target_link_libraries(${PROJECT_NAME}_trajectory fov_act_map_depthmap)
else()
  message(STATUS "act_map not found - prebuilt visibility depth-map filtering will be disabled")
endif()
