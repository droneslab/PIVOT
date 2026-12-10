add_library(trajectory_optimizer trajectory_optimizer.h)
set_target_properties(trajectory_optimizer PROPERTIES LINKER_LANGUAGE CXX)
target_link_libraries(trajectory_optimizer PUBLIC Eigen3::Eigen)

if(voxblox_FOUND)
  target_link_libraries(trajectory_optimizer PUBLIC ${voxblox_LIBRARIES})
  target_include_directories(trajectory_optimizer PUBLIC ${voxblox_INCLUDE_DIRS})
endif()
