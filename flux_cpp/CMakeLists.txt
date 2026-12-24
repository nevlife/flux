cmake_minimum_required(VERSION 3.16)
project(flux_cpp VERSION 0.1.0 LANGUAGES CXX)

# flux for rclcpp nodes, over flux's C ABI.

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "" FORCE)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# The Rust core stays uninstrumented: thread finds races in this layer, not ones the core's atomics
# order. A separate build base keeps it apart from the normal build:
# colcon build --build-base build_tsan --install-base install_tsan --cmake-args -DFLUX_SANITIZER=thread
set(FLUX_SANITIZER "" CACHE STRING "Build with -fsanitize=<value> (thread, address, undefined)")
if(FLUX_SANITIZER)
  add_compile_options(-fsanitize=${FLUX_SANITIZER} -fno-omit-frame-pointer -g)
  add_link_options(-fsanitize=${FLUX_SANITIZER})
endif()

find_package(ament_cmake REQUIRED)
find_package(flux_ffi REQUIRED)
find_package(rclcpp REQUIRED)
# For flux/message_filters/subscriber.hpp, a public header.
find_package(message_filters REQUIRED)
find_package(std_msgs REQUIRED)

add_library(flux_cpp
  src/publisher.cpp
  src/subscription.cpp
  src/executor.cpp
  src/partitioned_executor.cpp
  src/group_member.cpp
  src/join.cpp)
add_library(flux::cpp ALIAS flux_cpp)
set_target_properties(flux_cpp PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(flux_cpp PUBLIC cxx_std_17)
target_compile_options(flux_cpp PRIVATE -Wall -Wextra -Werror)
target_include_directories(flux_cpp PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(flux_cpp PUBLIC
  flux::ffi rclcpp::rclcpp message_filters::message_filters ${std_msgs_TARGETS})

install(DIRECTORY include/ DESTINATION include)
install(TARGETS flux_cpp EXPORT flux_cppTargets
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
ament_export_targets(flux_cppTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(flux_ffi rclcpp message_filters std_msgs)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(rclcpp_lifecycle REQUIRED)
  foreach(t test_channel test_executor test_ros test_partitioned test_message_filters test_gpu
      test_arena test_join_sets)
    ament_add_gtest(${t} test/${t}.cpp TIMEOUT 120)
    target_link_libraries(${t} flux_cpp ${std_msgs_TARGETS} ${sensor_msgs_TARGETS})
    target_compile_options(${t} PRIVATE -Wall -Wextra -Werror)
  endforeach()
  target_link_libraries(test_partitioned ${rclcpp_lifecycle_TARGETS})
  target_compile_definitions(test_executor PRIVATE
    FLUX_PARKER_FALLBACK=$<BOOL:${flux_ffi_PARKER_FALLBACK}>)
  target_compile_definitions(test_gpu PRIVATE
    FLUX_KERNEL_LOG="${CMAKE_CURRENT_SOURCE_DIR}/../scripts/kernel_log.sh")
  # Again on the parker threads a kernel below 5.16 waits with, while flux_ffi has them reopened.
  if(flux_ffi_PARKER_FALLBACK)
    foreach(t test_executor test_ros test_partitioned)
      set(_result ${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/${t}_parked.gtest.xml)
      ament_add_test(${t}_parked
        COMMAND $<TARGET_FILE:${t}> --gtest_output=xml:${_result}
        RESULT_FILE ${_result}
        TIMEOUT 120
        ENV FLUX_DISABLE_FUTEX_WAITV=1)
    endforeach()
  endif()
  # Deadline arithmetic in the headers must not overflow; this makes an overflow abort the test.
  target_compile_options(test_channel PRIVATE
    -fsanitize=signed-integer-overflow -fno-sanitize-recover=signed-integer-overflow)
  target_link_options(test_channel PRIVATE -fsanitize=signed-integer-overflow)
  # The message_filters test reads a generated adapter, so generator, wire runtime and filter
  # are checked together.
  find_package(flux_gen REQUIRED)
  set(_adapters ${CMAKE_CURRENT_BINARY_DIR}/test_adapters)
  set(_msgs Stamped Item Blob)
  set(_args)
  set(_outs)
  foreach(m ${_msgs})
    string(TOLOWER ${m} _lower)
    list(APPEND _args --msg ${CMAKE_CURRENT_SOURCE_DIR}/test/msg/${m}.msg)
    list(APPEND _outs ${_adapters}/flux_test/flux/${_lower}.hpp)
  endforeach()
  add_custom_command(
    OUTPUT ${_outs}
    COMMAND "${FLUX_GEN_EXECUTABLE}" --pkg flux_test ${_args} --out-cpp ${_adapters}
    DEPENDS test/msg/Stamped.msg test/msg/Item.msg test/msg/Blob.msg "${FLUX_GEN_EXECUTABLE}"
    VERBATIM)
  # The documents' examples use the sensor_msgs/Image adapter flux_std_adapters installs.
  set(_image ${_adapters}/sensor_msgs/flux/image.hpp ${_adapters}/sensor_msgs/flux/image_ros.hpp)
  add_custom_command(
    OUTPUT ${_image}
    COMMAND "${FLUX_GEN_EXECUTABLE}" --pkg sensor_msgs
            --msg ${sensor_msgs_DIR}/../msg/Image.msg --out-cpp ${_adapters}
    DEPENDS ${sensor_msgs_DIR}/../msg/Image.msg "${FLUX_GEN_EXECUTABLE}"
    VERBATIM)
  add_custom_target(flux_cpp_test_adapters DEPENDS ${_outs} ${_image})
  foreach(t test_message_filters test_arena test_gpu test_ros)
    add_dependencies(${t} flux_cpp_test_adapters)
    target_include_directories(${t} PRIVATE ${_adapters})
  endforeach()
  # The arena again, with the malloc hook preloaded.
  find_library(FLUX_HEAPHOOK flux_heaphook HINTS ${flux_ffi_DIR}/../../../lib REQUIRED NO_DEFAULT_PATH)
  set(_result ${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/test_arena_hooked.gtest.xml)
  ament_add_test(test_arena_hooked
    COMMAND $<TARGET_FILE:test_arena> --gtest_output=xml:${_result}
    RESULT_FILE ${_result}
    TIMEOUT 120
    ENV LD_PRELOAD=${FLUX_HEAPHOOK})
  # flux/nvbufsurface.hpp where the Jetson Multimedia API is installed.
  find_path(NVBUFSURFACE_INCLUDE nvbufsurface.h HINTS /usr/src/jetson_multimedia_api/include)
  find_library(NVBUFSURFACE_LIB nvbufsurface HINTS /usr/lib/aarch64-linux-gnu/nvidia)
  find_library(NVBUFSURFTRANSFORM_LIB nvbufsurftransform HINTS /usr/lib/aarch64-linux-gnu/nvidia)
  if(NVBUFSURFACE_INCLUDE AND NVBUFSURFACE_LIB AND NVBUFSURFTRANSFORM_LIB)
    ament_add_gtest(test_nvbufsurface test/test_nvbufsurface.cpp TIMEOUT 120)
    target_include_directories(test_nvbufsurface PRIVATE ${NVBUFSURFACE_INCLUDE})
    target_link_libraries(test_nvbufsurface flux_cpp ${NVBUFSURFACE_LIB} ${NVBUFSURFTRANSFORM_LIB})
    target_compile_options(test_nvbufsurface PRIVATE -Wall -Wextra -Werror)
  endif()
  ament_add_gtest(test_doc_examples test/test_doc_examples.cpp TIMEOUT 120)
  target_link_libraries(test_doc_examples flux_cpp ${sensor_msgs_TARGETS})
  target_compile_options(test_doc_examples PRIVATE -Wall -Wextra -Werror)
  add_dependencies(test_doc_examples flux_cpp_test_adapters)
  target_include_directories(test_doc_examples PRIVATE ${_adapters})
endif()

ament_package()
