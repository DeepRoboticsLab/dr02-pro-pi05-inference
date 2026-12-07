cmake_minimum_required(VERSION 3.16)
project(dr02_pro_inference LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(DR02_PRO_INFERENCE_BUILD_RUNTIME "Build the bimanual ROS 2 / RealSense robot runtime" ON)

find_package(Boost REQUIRED COMPONENTS system)
find_package(Threads REQUIRED)

add_library(dr02_pro_inference_protocol
  src/openpi_protocol.cpp
  src/websocket_policy_client.cpp
)
target_include_directories(dr02_pro_inference_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(dr02_pro_inference_protocol PUBLIC Boost::system Threads::Threads)
target_compile_options(dr02_pro_inference_protocol PRIVATE -Wall -Wextra -Wpedantic)

if(DR02_PRO_INFERENCE_BUILD_RUNTIME)
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(drdds REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(realsense2 QUIET)

  if(realsense2_FOUND)
    set(camera_source src/camera_manager.cpp)
  else()
    message(WARNING "librealsense2 not found: building a camera-disabled runtime")
    set(camera_source src/camera_manager_stub.cpp)
  endif()

  add_executable(inference
    src/main.cpp
    ${camera_source}
    src/policy_worker.cpp
    src/robot_controller.cpp
  )
  ament_target_dependencies(inference rclcpp drdds sensor_msgs std_msgs)
  target_link_libraries(inference dr02_pro_inference_protocol Threads::Threads)
  if(realsense2_FOUND)
    target_link_libraries(inference realsense2::realsense2)
  endif()
  target_compile_options(inference PRIVATE -Wall -Wextra -Wpedantic)

  install(TARGETS dr02_pro_inference_protocol inference
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
  install(DIRECTORY include/ DESTINATION include)
  ament_package()
endif()

include(CTest)
if(BUILD_TESTING)
  add_executable(protocol_test test/protocol_test.cpp)
  target_link_libraries(protocol_test PRIVATE dr02_pro_inference_protocol)
  target_compile_options(protocol_test PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME protocol_test COMMAND protocol_test)

  add_executable(action_chunk_json_writer_test
    test/action_chunk_json_writer_test.cpp
  )
  target_include_directories(action_chunk_json_writer_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  target_compile_options(action_chunk_json_writer_test PRIVATE
    -Wall -Wextra -Wpedantic
  )
  add_test(NAME action_chunk_json_writer_test
    COMMAND action_chunk_json_writer_test
  )

  add_executable(bimanual_mapping_test test/bimanual_mapping_test.cpp)
  target_include_directories(bimanual_mapping_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  target_compile_options(bimanual_mapping_test PRIVATE
    -Wall -Wextra -Wpedantic
  )
  add_test(NAME bimanual_mapping_test COMMAND bimanual_mapping_test)

  add_executable(control_trace_csv_writer_test
    test/control_trace_csv_writer_test.cpp
  )
  target_include_directories(control_trace_csv_writer_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  target_compile_options(control_trace_csv_writer_test PRIVATE
    -Wall -Wextra -Wpedantic
  )
  add_test(NAME control_trace_csv_writer_test
    COMMAND control_trace_csv_writer_test
  )
endif()
