cmake_minimum_required(VERSION 3.16)
project(DroneLandingPadTracker LANGUAGES CXX)

# Linux / WSL only: the processes use POSIX shared memory and named semaphores.
if(NOT UNIX)
    message(FATAL_ERROR "Build this project inside Linux / WSL (it uses POSIX shm_open / sem_open).")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# Dependencies
find_package(OpenCV REQUIRED)
find_package(Threads REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(ZMQ REQUIRED IMPORTED_TARGET libzmq)   # zmq.hpp (cppzmq) is header-only on top of libzmq

# Put the executables in Processes/, next to the sources (they are already in .gitignore)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/Processes)

foreach(proc video_player slow_algorithm fast_algorithm)
    add_executable(${proc} Processes/${proc}.cpp)
    target_include_directories(${proc} PRIVATE ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(${proc} PRIVATE ${OpenCV_LIBS} PkgConfig::ZMQ Threads::Threads rt)
endforeach()

# `cmake --build build --target run` builds everything, then starts
# video_player -> slow_algorithm -> fast_algorithm in that order.
add_custom_target(run
    COMMAND bash ${CMAKE_SOURCE_DIR}/run.sh
    DEPENDS video_player slow_algorithm fast_algorithm
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    USES_TERMINAL
)
