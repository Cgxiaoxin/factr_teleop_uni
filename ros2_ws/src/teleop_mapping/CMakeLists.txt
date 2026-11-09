cmake_minimum_required(VERSION 3.16)
project(teleop_mapping)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})

add_library(joint_mapping src/joint_mapping.cpp)
target_compile_features(joint_mapping PUBLIC cxx_std_17)
target_include_directories(joint_mapping PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(joint_mapping PROPERTIES POSITION_INDEPENDENT_CODE ON)
install(TARGETS joint_mapping EXPORT export_joint_mapping
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(FILES README.md LICENSE LICENSE.upstream-MIT THIRD_PARTY_NOTICES.md DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_joint_mapping HAS_LIBRARY_TARGET NAMESPACE teleop_mapping::)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_joint_mapping test/test_joint_mapping.cpp)
  target_link_libraries(test_joint_mapping joint_mapping)
  ament_add_pytest_test(test_sync_mapping test/test_sync_mapping.py)
endif()
ament_package()
