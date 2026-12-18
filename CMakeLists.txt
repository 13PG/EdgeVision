cmake_minimum_required(VERSION 3.16)
project(EdgeVision LANGUAGES CXX)

set(RKNPU2_ROOT "" CACHE PATH "Rockchip rknpu2 v1.4.0 checkout")
set(EDGEVISION_BINARY_NAME "edgevisiond-v2" CACHE STRING "Output executable name")
set(RKNN_API_DIR "${RKNPU2_ROOT}/runtime/RK356X/Linux/librknn_api")
if(NOT EXISTS "${RKNN_API_DIR}/include/rknn_api.h" OR
   NOT EXISTS "${RKNN_API_DIR}/aarch64/librknnrt.so")
    message(FATAL_ERROR "Set RKNPU2_ROOT to the Rockchip rknpu2 v1.4.0 checkout")
endif()

set(OpenCV_DIR "${RKNPU2_ROOT}/examples/3rdparty/opencv/opencv-linux-aarch64/share/OpenCV")
find_package(OpenCV CONFIG REQUIRED COMPONENTS core imgcodecs imgproc
             PATHS "${OpenCV_DIR}" NO_DEFAULT_PATH)
find_package(Threads REQUIRED)

add_executable(edgevisiond-v2
    src/main.cpp src/config_store.cpp src/eeprom_config.cpp
    src/camera.cpp src/preview.cpp src/person_detector.cpp src/vision.cpp src/imu.cpp src/event_store.cpp
    src/remote.cpp)
target_compile_features(edgevisiond-v2 PRIVATE cxx_std_17)
target_compile_definitions(edgevisiond-v2 PRIVATE EDGEVISION_WITH_RKNN)
target_compile_options(edgevisiond-v2 PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(edgevisiond-v2 SYSTEM PRIVATE "${RKNN_API_DIR}/include" ${OpenCV_INCLUDE_DIRS})
set(RGA_INCLUDE_DIR "${RKNPU2_ROOT}/examples/3rdparty/rga/RK356X/include")
if(EXISTS "${RGA_INCLUDE_DIR}/im2d.h")
    target_include_directories(edgevisiond-v2 SYSTEM PRIVATE "${RGA_INCLUDE_DIR}")
    target_compile_definitions(edgevisiond-v2 PRIVATE EDGEVISION_WITH_RGA)
endif()
target_link_directories(edgevisiond-v2 PRIVATE "${RKNN_API_DIR}/aarch64")
target_link_libraries(edgevisiond-v2 PRIVATE rknnrt ${OpenCV_LIBS} Threads::Threads ${CMAKE_DL_LIBS})
# 目标板通过动态加载器查找设备上现有的 librknnrt.so。
set_target_properties(edgevisiond-v2 PROPERTIES SKIP_BUILD_RPATH TRUE OUTPUT_NAME "${EDGEVISION_BINARY_NAME}")
