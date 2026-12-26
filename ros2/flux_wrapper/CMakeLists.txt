cmake_minimum_required(VERSION 3.16)
project(flux_wrapper VERSION 0.0.0 LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "" FORCE)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(message_filters REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_typesupport_introspection_cpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# The build environment decides, not whether flux happens to be found: package.xml declares the
# flux dependency under the same condition, so colcon builds flux first exactly when it is used.
if("$ENV{ENABLE_FLUX}" STREQUAL "1")
  set(FLUX_WRAPPER_WITH_FLUX 1)
else()
  set(FLUX_WRAPPER_WITH_FLUX 0)
endif()

add_library(flux_wrapper INTERFACE)
target_include_directories(flux_wrapper INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
# The introspection type support copies a message but its data (detail/copy_but_data.hpp).
target_link_libraries(flux_wrapper INTERFACE
  rclcpp::rclcpp rosidl_typesupport_introspection_cpp::rosidl_typesupport_introspection_cpp
  message_filters::message_filters ${builtin_interfaces_TARGETS} ${sensor_msgs_TARGETS} ${std_msgs_TARGETS})
set(flux_dependencies)
if(FLUX_WRAPPER_WITH_FLUX)
  find_package(flux_cpp REQUIRED)
  find_package(flux_std_adapters REQUIRED)
  target_link_libraries(flux_wrapper INTERFACE flux_cpp::flux_cpp)
  target_include_directories(flux_wrapper INTERFACE ${flux_std_adapters_INCLUDE_DIRS})
  target_compile_definitions(flux_wrapper INTERFACE USE_FLUX_ENABLED)
  set(flux_dependencies flux_cpp flux_std_adapters)
  # Python reads the build's choice here, so it takes the flux path exactly when C++ does.
  ament_index_register_resource(flux_wrapper_with_flux CONTENT "1")
endif()

# Device::Cuda works only in a build that found the CUDA toolkit; elsewhere it falls back to Host.
find_package(CUDAToolkit QUIET)
if(CUDAToolkit_FOUND)
  set(FLUX_WRAPPER_WITH_CUDA 1)
  target_link_libraries(flux_wrapper INTERFACE CUDA::cudart)
  target_compile_definitions(flux_wrapper INTERFACE FLUX_WRAPPER_CUDA)
else()
  set(FLUX_WRAPPER_WITH_CUDA 0)
endif()

# The JPEG encoders of PublisherOptions::compressed: libjpeg-turbo, and nvJPEG where the toolkit
# has it. Compiled once here so that a node does not compile against libjpeg or nvJPEG itself.
find_package(JPEG REQUIRED)
add_library(flux_wrapper_jpeg SHARED src/jpeg.cpp)
target_include_directories(flux_wrapper_jpeg PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(flux_wrapper_jpeg PRIVATE JPEG::JPEG)
target_compile_options(flux_wrapper_jpeg PRIVATE -Wall -Wextra -Wpedantic -Werror)
if(CUDAToolkit_FOUND)
  target_link_libraries(flux_wrapper_jpeg PRIVATE CUDA::cudart)
  target_compile_definitions(flux_wrapper_jpeg PRIVATE FLUX_WRAPPER_CUDA)
  if(TARGET CUDA::nvjpeg)
    target_link_libraries(flux_wrapper_jpeg PRIVATE CUDA::nvjpeg)
    target_compile_definitions(flux_wrapper_jpeg PRIVATE FLUX_WRAPPER_NVJPEG)
  endif()
endif()
target_link_libraries(flux_wrapper INTERFACE flux_wrapper_jpeg)

# PublisherOptions::decimated's point sampler, compiled once as the JPEG coders are.
add_library(flux_wrapper_cloud SHARED src/cloud.cpp)
target_include_directories(flux_wrapper_cloud PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_options(flux_wrapper_cloud PRIVATE -Wall -Wextra -Wpedantic -Werror)
target_link_libraries(flux_wrapper INTERFACE flux_wrapper_cloud)

# The compressor as a node, for a publisher that cannot be changed.
find_package(rclcpp_components REQUIRED)
add_library(flux_wrapper_image_compressor SHARED src/image_compressor_node.cpp)
target_link_libraries(flux_wrapper_image_compressor PRIVATE
  flux_wrapper rclcpp_components::component)
target_compile_options(flux_wrapper_image_compressor PRIVATE -Wall -Wextra -Wpedantic -Werror)
rclcpp_components_register_node(flux_wrapper_image_compressor
  PLUGIN "flux_wrapper::ImageCompressorNode" EXECUTABLE image_compressor)
add_library(flux_wrapper_cloud_decimator SHARED src/cloud_decimator_node.cpp)
target_link_libraries(flux_wrapper_cloud_decimator PRIVATE
  flux_wrapper rclcpp_components::component)
target_compile_options(flux_wrapper_cloud_decimator PRIVATE -Wall -Wextra -Wpedantic -Werror)
rclcpp_components_register_node(flux_wrapper_cloud_decimator
  PLUGIN "flux_wrapper::CloudDecimatorNode" EXECUTABLE cloud_decimator)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(flux_wrapper_test_msgs REQUIRED)
  ament_add_gtest_executable(test_flux_wrapper test/test_flux_wrapper.cpp)
  # libjpeg decodes what the compressor encoded.
  target_link_libraries(test_flux_wrapper flux_wrapper ${flux_wrapper_test_msgs_TARGETS} JPEG::JPEG)
  # The test replaces operator new and delete with malloc and free; once optimized, GCC inlines them
  # and takes each delete for a free of a new.
  target_compile_options(test_flux_wrapper PRIVATE -Wall -Wextra -Wpedantic -Werror
    -Wno-mismatched-new-delete)
  # Each run switch the build can take; a build without flux takes only the ROS path.
  set(runs 0)
  if(FLUX_WRAPPER_WITH_FLUX)
    list(APPEND runs 1)
  endif()
  foreach(run ${runs})
    ament_add_gtest_test(test_flux_wrapper TEST_NAME test_flux_wrapper_run${run}
      ENV ENABLE_FLUX=${run} FLUX_WRAPPER_EXPECT_FLUX=${run}
      FLUX_WRAPPER_PY_TEST=${CMAKE_CURRENT_SOURCE_DIR}/test/test_flux_wrapper.py TIMEOUT 60)
    ament_add_pytest_test(test_flux_wrapper_py_run${run} test/test_flux_wrapper.py
      ENV ENABLE_FLUX=${run} FLUX_WRAPPER_EXPECT_FLUX=${run} TIMEOUT 60)
  endforeach()
  if(FLUX_WRAPPER_WITH_FLUX)
    # The surface of the build with flux, which reads flux_py's test_surface and imports flux.
    ament_add_pytest_test(test_wrapper_surface test/test_wrapper_surface.py TIMEOUT 60)
    # env -u: the run must not inherit ENABLE_FLUX from the shell that started the tests.
    set(result "${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/test_flux_wrapper_unset.gtest.xml")
    ament_add_test(test_flux_wrapper_unset
      COMMAND env -u ENABLE_FLUX $<TARGET_FILE:test_flux_wrapper> --gtest_output=xml:${result}
      OUTPUT_FILE "${CMAKE_BINARY_DIR}/ament_cmake_gtest/test_flux_wrapper_unset.txt"
      RESULT_FILE "${result}"
      ENV FLUX_WRAPPER_EXPECT_FLUX=0 TIMEOUT 60)
    # A type without an adapter stops a build with flux at the static_assert that says what to
    # include. The test builds the target and passes on that message, not on the exit code.
    add_executable(test_no_adapter EXCLUDE_FROM_ALL test/no_adapter.cpp)
    target_link_libraries(test_no_adapter flux_wrapper)
    add_test(NAME test_no_adapter
      COMMAND ${CMAKE_COMMAND} --build ${CMAKE_BINARY_DIR} --target test_no_adapter)
    set_tests_properties(test_no_adapter PROPERTIES
      PASS_REGULAR_EXPRESSION "no flux adapter for this message type" TIMEOUT 120)
  endif()
endif()

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS flux_wrapper flux_wrapper_jpeg flux_wrapper_cloud EXPORT export_flux_wrapper
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS flux_wrapper_image_compressor flux_wrapper_cloud_decimator
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_flux_wrapper)
ament_export_dependencies(
  builtin_interfaces message_filters rclcpp rosidl_typesupport_introspection_cpp sensor_msgs std_msgs
  ${flux_dependencies})

ament_python_install_package(${PROJECT_NAME})

ament_package(CONFIG_EXTRAS cmake/flux_wrapper-extras.cmake.in)
