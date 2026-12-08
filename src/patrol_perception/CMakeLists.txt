cmake_minimum_required(VERSION 3.10)
project(patrol_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

option(PATROL_ENABLE_TENSORRT "Enable TensorRT backend if found" ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc videoio highgui dnn)

# Architecture-aware hints (Jetson aarch64 vs Laptop x86_64)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
  set(PATROL_ARCH_TRIPLET "aarch64-linux-gnu")
  set(PATROL_TRT_INC_HINTS
    /opt/trt-include /usr/include/aarch64-linux-gnu /usr/include /usr/local/include)
  set(PATROL_TRT_LIB_HINTS
    /opt/trt-lib /usr/lib/aarch64-linux-gnu /usr/lib /usr/local/lib)
  set(PATROL_CUDA_INC_HINTS
    /usr/local/cuda-11.4/include /usr/local/cuda/include /usr/include)
  set(PATROL_CUDA_LIB_HINTS
    /usr/local/cuda-11.4/lib64 /usr/local/cuda/lib64 /usr/lib/aarch64-linux-gnu)
else()
  set(PATROL_ARCH_TRIPLET "x86_64-linux-gnu")
  set(PATROL_TRT_INC_HINTS
    /usr/include/x86_64-linux-gnu /usr/local/tensorrt/include /opt/tensorrt/include
    /opt/trt-include /usr/include /usr/local/include)
  set(PATROL_TRT_LIB_HINTS
    /usr/lib/x86_64-linux-gnu /usr/local/tensorrt/lib /opt/tensorrt/lib
    /opt/trt-lib /usr/lib /usr/local/lib)
  set(PATROL_CUDA_INC_HINTS
    /usr/local/cuda/include /usr/include)
  set(PATROL_CUDA_LIB_HINTS
    /usr/local/cuda/lib64 /usr/lib/x86_64-linux-gnu)
endif()

if(DEFINED ENV{TENSORRT_DIR} AND NOT "$ENV{TENSORRT_DIR}" STREQUAL "")
  list(PREPEND PATROL_TRT_INC_HINTS "$ENV{TENSORRT_DIR}/include")
  list(PREPEND PATROL_TRT_LIB_HINTS "$ENV{TENSORRT_DIR}/lib" "$ENV{TENSORRT_DIR}/lib64")
endif()
if(DEFINED ENV{CUDA_HOME} AND NOT "$ENV{CUDA_HOME}" STREQUAL "")
  list(PREPEND PATROL_CUDA_INC_HINTS "$ENV{CUDA_HOME}/include")
  list(PREPEND PATROL_CUDA_LIB_HINTS "$ENV{CUDA_HOME}/lib64" "$ENV{CUDA_HOME}/lib")
endif()

# Priority 1: TensorRT C++ (8.5.2 on Jetson aarch64 / 8.x-10.x on Laptop x86_64)
set(PATROL_HAS_TRT OFF)
set(PATROL_HAS_TRT_PLUGIN OFF)
if(PATROL_ENABLE_TENSORRT)
  find_path(TRT_INCLUDE_DIR NvInfer.h HINTS ${PATROL_TRT_INC_HINTS})
  find_library(TRT_LIB NAMES nvinfer libnvinfer.so.10 libnvinfer.so.8
    HINTS ${PATROL_TRT_LIB_HINTS})
  find_path(CUDA_INCLUDE_DIR cuda_runtime_api.h HINTS ${PATROL_CUDA_INC_HINTS})
  find_library(CUDART_LIB NAMES cudart libcudart.so.13 libcudart.so.12 libcudart.so.11.0
    HINTS ${PATROL_CUDA_LIB_HINTS})

  if(TRT_INCLUDE_DIR AND TRT_LIB AND CUDA_INCLUDE_DIR AND CUDART_LIB)
    set(PATROL_HAS_TRT ON)
    find_path(TRT_PLUGIN_INCLUDE_DIR NvInferPlugin.h
      HINTS ${TRT_INCLUDE_DIR} ${PATROL_TRT_INC_HINTS})
    find_library(TRT_PLUGIN_LIB NAMES nvinfer_plugin libnvinfer_plugin.so.10 libnvinfer_plugin.so.8
      HINTS ${PATROL_TRT_LIB_HINTS})
    if(TRT_PLUGIN_INCLUDE_DIR AND TRT_PLUGIN_LIB)
      set(PATROL_HAS_TRT_PLUGIN ON)
    endif()
  endif()
endif()

# Priority 2: ONNX Runtime C++ (Laptop x86_64 / Docker, full YOLOv11 C2PSA support)
set(ORT_SEARCH_ROOTS "")
if(DEFINED ONNXRUNTIME_DIR AND NOT "${ONNXRUNTIME_DIR}" STREQUAL "")
  list(APPEND ORT_SEARCH_ROOTS "${ONNXRUNTIME_DIR}")
endif()
if(DEFINED ENV{ONNXRUNTIME_DIR} AND NOT "$ENV{ONNXRUNTIME_DIR}" STREQUAL "")
  list(APPEND ORT_SEARCH_ROOTS "$ENV{ONNXRUNTIME_DIR}")
endif()
list(APPEND ORT_SEARCH_ROOTS /opt/onnxruntime /usr/local /usr)

find_path(ORT_INCLUDE_DIR onnxruntime_cxx_api.h
  HINTS ${ORT_SEARCH_ROOTS}
  PATH_SUFFIXES include include/onnxruntime include/onnxruntime/core/session)
find_library(ORT_LIB NAMES onnxruntime
  HINTS ${ORT_SEARCH_ROOTS}
  PATH_SUFFIXES lib lib64 lib/${PATROL_ARCH_TRIPLET})

set(PATROL_HAS_ORT OFF)
if(ORT_INCLUDE_DIR AND ORT_LIB)
  set(PATROL_HAS_ORT ON)
endif()

message(STATUS
  "[patrol_perception] Arch=${CMAKE_SYSTEM_PROCESSOR} | Backends: TRT=${PATROL_HAS_TRT}, ORT=${PATROL_HAS_ORT}, OpenCV_DNN=ON")

add_library(yolo_detector_component SHARED
  src/yolo11_engine.cpp
  src/yolo_detector_node.cpp
)

target_compile_features(yolo_detector_component PUBLIC cxx_std_17)
target_include_directories(yolo_detector_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_include_directories(yolo_detector_component SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})

ament_target_dependencies(yolo_detector_component
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
  cv_bridge
)

target_link_libraries(yolo_detector_component ${OpenCV_LIBS})
target_compile_definitions(yolo_detector_component PRIVATE PATROL_USE_OPENCV_DNN=1)

if(PATROL_HAS_TRT)
  target_compile_definitions(yolo_detector_component PRIVATE PATROL_USE_TENSORRT=1)
  target_include_directories(yolo_detector_component SYSTEM PRIVATE
    ${TRT_INCLUDE_DIR} ${CUDA_INCLUDE_DIR})
  target_link_libraries(yolo_detector_component ${TRT_LIB} ${CUDART_LIB})
  if(PATROL_HAS_TRT_PLUGIN)
    target_compile_definitions(yolo_detector_component PRIVATE PATROL_USE_TRT_PLUGIN=1)
    target_link_libraries(yolo_detector_component ${TRT_PLUGIN_LIB})
  endif()
endif()

if(PATROL_HAS_ORT)
  target_compile_definitions(yolo_detector_component PRIVATE PATROL_USE_ONNXRUNTIME=1)
  target_include_directories(yolo_detector_component SYSTEM PRIVATE ${ORT_INCLUDE_DIR})
  target_link_libraries(yolo_detector_component ${ORT_LIB})
endif()

set_target_properties(yolo_detector_component PROPERTIES
  INSTALL_RPATH_USE_LINK_PATH TRUE
)

rclcpp_components_register_node(yolo_detector_component
  PLUGIN "patrol_perception::YoloDetectorNode"
  EXECUTABLE yolo_detector_node
)

set_target_properties(yolo_detector_node PROPERTIES
  INSTALL_RPATH_USE_LINK_PATH TRUE
)

install(TARGETS yolo_detector_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS yolo_detector_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/
  DESTINATION include)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest QUIET)
  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(test_depth_fusion test/test_depth_fusion.cpp)
    if(TARGET test_depth_fusion)
      target_include_directories(test_depth_fusion PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
      target_include_directories(test_depth_fusion SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
      target_link_libraries(test_depth_fusion ${OpenCV_LIBS})
      target_compile_features(test_depth_fusion PUBLIC cxx_std_17)
    endif()
  endif()
  find_package(ament_lint_auto QUIET)
  if(ament_lint_auto_FOUND)
    set(ament_cmake_copyright_FOUND TRUE)
    set(ament_cmake_cpplint_FOUND TRUE)
    ament_lint_auto_find_test_dependencies()
  endif()
endif()

ament_package()
