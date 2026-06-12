cmake_minimum_required(VERSION 3.10)
project(D500LidarProj)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# FetchContent für externe Dependencies
include(FetchContent)

# BreezySLAM - Leichtgewichtiger SLAM für embedded Systems
FetchContent_Declare(
        breezyslam
        GIT_REPOSITORY https://github.com/simondlevy/BreezySLAM.git
        GIT_TAG        master
)
FetchContent_MakeAvailable(breezyslam)

# Include-Verzeichnisse - mit absoluten Pfaden
set(LIDAR_INCLUDE_DIR ${CMAKE_SOURCE_DIR}/ldrobot-lidar-ros2-main/ldlidar_component/driver/include)

include_directories(${LIDAR_INCLUDE_DIR})
# C++ Header-Only Wrapper
include_directories(${breezyslam_SOURCE_DIR}/cpp)
# C Core-Implementierung Header
include_directories(${breezyslam_SOURCE_DIR}/c)

# BreezySLAM C-Quellen (NUR die .c Dateien - die C++ Header sind header-only!)
set(BREEZYSLAM_SOURCES
        ${breezyslam_SOURCE_DIR}/c/coreslam.c
        ${breezyslam_SOURCE_DIR}/c/coreslam_sisd.c
        ${breezyslam_SOURCE_DIR}/c/random.c
        ${breezyslam_SOURCE_DIR}/c/ziggurat.c
)

# Executable
add_executable(D500LidarProj
        ldrobot-lidar-ros2-main/ldlidar_component/driver/src/cmd_interface_linux.cpp
        ldrobot-lidar-ros2-main/ldlidar_component/driver/src/lipkg.cpp
        ldrobot-lidar-ros2-main/ldlidar_component/driver/src/tofbf.cpp
        ldrobot-lidar-ros2-main/ldlidar_component/driver/src/main.cpp
        ${BREEZYSLAM_SOURCES}
)

# Include-Verzeichnisse auch für das Target setzen (sicherer)
target_include_directories(D500LidarProj PRIVATE
        ${LIDAR_INCLUDE_DIR}
        ${breezyslam_SOURCE_DIR}/cpp
        ${breezyslam_SOURCE_DIR}/c
)

# Pthread für Threads
find_package(Threads REQUIRED)
target_link_libraries(D500LidarProj Threads::Threads)