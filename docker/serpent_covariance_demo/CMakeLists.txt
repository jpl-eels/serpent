cmake_minimum_required(VERSION 3.0)
project(serpent_covariance_demo LANGUAGES CXX)

find_package(catkin REQUIRED COMPONENTS serpent pointcloud_tools eigen_ext eigen_ros)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)

catkin_package()

# serpent's catkin_package() exports no INCLUDE_DIRS; its covariance code is header-only templates, so use the
# source tree headers directly (this package lives in <repo>/docker/serpent_covariance_demo).
set(SERPENT_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../serpent/include)

add_executable(covariance_demo src/covariance_demo.cpp)
target_include_directories(covariance_demo SYSTEM PUBLIC ${EIGEN3_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS} ${catkin_INCLUDE_DIRS} ${SERPENT_INCLUDE_DIR})
target_link_libraries(covariance_demo ${PCL_LIBRARIES} ${catkin_LIBRARIES})
target_compile_definitions(covariance_demo PUBLIC PCL_NO_PRECOMPILE)
set_target_properties(covariance_demo PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
