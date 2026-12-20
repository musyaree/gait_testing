cmake_minimum_required(VERSION 3.8)
project(hokou)

# an unoptimized build misses the 8 ms tick when it replans
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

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
find_package(Eigen3 REQUIRED)
find_package(coal REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(aruku_interfaces REQUIRED)
find_package(competition_interfaces REQUIRED)
find_package(kansei_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tachimawari_interfaces REQUIRED)

set(PLACO_ROOT "$ENV{HOME}/Applications/placo" CACHE PATH "PlaCo source and build checkout")
set(PLACO_INCLUDE_DIRS "${PLACO_ROOT}/src" "${PLACO_ROOT}/thirdparty/qpmad/include")
set(PLACO_LIBRARY "${PLACO_ROOT}/build/liblibplaco.so" CACHE FILEPATH "PlaCo library")
get_filename_component(PLACO_LIBRARY_DIRECTORY "${PLACO_LIBRARY}" DIRECTORY)

# pure walking logic without ros or placo
add_library(${PROJECT_NAME} SHARED
  "src/${PROJECT_NAME}/config/walk_config.cpp"
  "src/${PROJECT_NAME}/process/command_shaper.cpp"
  "src/${PROJECT_NAME}/process/joint_mapper.cpp"
  "src/${PROJECT_NAME}/process/odometry.cpp"
  "src/${PROJECT_NAME}/process/stand_ease.cpp"
  "src/${PROJECT_NAME}/process/walk_engine.cpp"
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

# the only target that uses placo
add_library(${PROJECT_NAME}_gait SHARED
  "src/${PROJECT_NAME}/gait/gait_planner.cpp"
  "src/${PROJECT_NAME}/gait/urdf.cpp"
)

target_include_directories(${PROJECT_NAME}_gait PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_include_directories(${PROJECT_NAME}_gait SYSTEM PRIVATE ${PLACO_INCLUDE_DIRS})

target_link_libraries(${PROJECT_NAME}_gait ${PROJECT_NAME} ${PLACO_LIBRARY} Eigen3::Eigen coal::coal)
set_target_properties(${PROJECT_NAME}_gait PROPERTIES
  BUILD_RPATH "${PLACO_LIBRARY_DIRECTORY}"
  INSTALL_RPATH "${PLACO_LIBRARY_DIRECTORY}")

# the only target that uses ros
add_executable(main
  "src/${PROJECT_NAME}/main.cpp"
  "src/${PROJECT_NAME}/node/walk_node.cpp"
)
target_link_libraries(main ${PROJECT_NAME}_gait)
ament_target_dependencies(main
  ament_index_cpp
  aruku_interfaces
  competition_interfaces
  kansei_interfaces
  rclcpp
  tachimawari
  tachimawari_interfaces
)
set_target_properties(main PROPERTIES INSTALL_RPATH "${PLACO_LIBRARY_DIRECTORY}")
install(TARGETS main DESTINATION "lib/${PROJECT_NAME}")

install(DIRECTORY "include" DESTINATION ".")

install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_gait
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION "lib"
  LIBRARY DESTINATION "lib"
  RUNTIME DESTINATION "bin"
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(${PROJECT_NAME}_test
    "test/command_shaper_test.cpp"
    "test/joint_mapper_test.cpp"
    "test/odometry_test.cpp"
    "test/stand_ease_test.cpp"
    "test/walk_config_test.cpp"
    "test/walk_engine_test.cpp"
    "test/walk_state_test.cpp"
  )
  target_link_libraries(${PROJECT_NAME}_test ${PROJECT_NAME})

  # loads the real robot model through placo, still without ros
  ament_add_gtest(${PROJECT_NAME}_gait_test
    "test/gait_planner_test.cpp"
    "test/gait_walk_test.cpp"
    "test/urdf_test.cpp"
    TIMEOUT 300
  )
  target_link_libraries(${PROJECT_NAME}_gait_test ${PROJECT_NAME}_gait)
  target_compile_definitions(${PROJECT_NAME}_gait_test PRIVATE
    HOKOU_ROBOT_MODEL_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/../robot_model")
  set_tests_properties(${PROJECT_NAME}_gait_test PROPERTIES LABELS "placo")
endif()

ament_export_dependencies(jitsuyo keisan nlohmann_json tachimawari)
ament_export_include_directories("include")
ament_export_libraries(${PROJECT_NAME} ${PROJECT_NAME}_gait)
ament_package()
