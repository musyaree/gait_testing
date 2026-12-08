cmake_minimum_required(VERSION 3.8)
project(hokou)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -fPIC)
endif()

option(HOKOU_COVERAGE "Build with gcov instrumentation" OFF)
if(HOKOU_COVERAGE)
  add_compile_options(--coverage -O0)
  add_link_options(--coverage)
endif()

find_package(ament_cmake REQUIRED)
find_package(jitsuyo REQUIRED)
find_package(keisan REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(tachimawari REQUIRED)

# Pure walking logic without ROS or PlaCo
add_library(${PROJECT_NAME} SHARED
  "src/${PROJECT_NAME}/config/walk_config.cpp"
  "src/${PROJECT_NAME}/process/command_shaper.cpp"
  "src/${PROJECT_NAME}/process/joint_mapper.cpp"
  "src/${PROJECT_NAME}/process/odometry.cpp"
  "src/${PROJECT_NAME}/process/walk_state.cpp"
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

ament_target_dependencies(${PROJECT_NAME}
  jitsuyo
  keisan
  nlohmann_json
  tachimawari
)

install(DIRECTORY "include" DESTINATION ".")

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION "lib"
  LIBRARY DESTINATION "lib"
  RUNTIME DESTINATION "bin"
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(${PROJECT_NAME}_test
    "test/command_shaper_test.cpp"
    "test/conversion_test.cpp"
    "test/joint_mapper_test.cpp"
    "test/odometry_test.cpp"
    "test/walk_config_test.cpp"
    "test/walk_state_test.cpp"
  )
  target_link_libraries(${PROJECT_NAME}_test ${PROJECT_NAME})
endif()

ament_export_dependencies(jitsuyo keisan nlohmann_json tachimawari)
ament_export_include_directories("include")
ament_export_libraries(${PROJECT_NAME})
ament_package()
