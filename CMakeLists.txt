cmake_minimum_required(VERSION 3.20)
project(kalman_fgo CXX)
set(CMAKE_CXX_STANDARD 17)

find_package(GTSAM REQUIRED)

add_executable(fgo_test fgo_test.cpp)
target_link_libraries(fgo_test gtsam)

add_executable(jacobian_test jacobian_test.cpp)
target_link_libraries(jacobian_test gtsam)