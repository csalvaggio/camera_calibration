cmake_minimum_required(VERSION 3.20)
project(camera_calibration_tools LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui videoio calib3d)

add_executable(capture_checkerboard_images capture_checkerboard_images.cpp)
target_link_libraries(capture_checkerboard_images PRIVATE ${OpenCV_LIBS})

add_executable(solve_calibration solve_calibration.cpp)
target_link_libraries(solve_calibration PRIVATE ${OpenCV_LIBS})

add_executable(undistort_images undistort_images.cpp)
target_link_libraries(undistort_images PRIVATE ${OpenCV_LIBS})

foreach(target capture_checkerboard_images solve_calibration undistort_images)
    set_target_properties(${target} PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
    )
endforeach()
