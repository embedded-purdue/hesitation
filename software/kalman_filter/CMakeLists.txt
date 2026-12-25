cmake_minimum_required(VERSION 3.16)
project(kalman_filter LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Eigen3 REQUIRED NO_MODULE)

add_library(kalman_filter STATIC
  src/estimator_bank.cpp
  src/mekf.cpp
  src/orbit_ekf.cpp
  src/scalar_kf.cpp
  src/sensor_models.cpp
  src/thermal_power_ekf.cpp
)
target_include_directories(kalman_filter PUBLIC include)
target_link_libraries(kalman_filter PUBLIC Eigen3::Eigen)
target_compile_options(kalman_filter PRIVATE -Wall -Wextra -Wpedantic)

enable_testing()
add_executable(test_mekf tests/test_mekf.cpp)
target_link_libraries(test_mekf PRIVATE kalman_filter)
add_test(NAME test_mekf COMMAND test_mekf)
