cmake_minimum_required(VERSION 3.14)
project(SwarmProject)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(MAVSDK REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)

# Gazebo transport SADECE SITL için gerekli. Gerçek uçuşta (v4l2 kamera)
# kullanılmıyor. Bulunamazsa GZ desteği olmadan da derlenir.
find_package(gz-transport13 QUIET)
if(gz-transport13_FOUND)
    find_package(gz-msgs10 QUIET)
    if(NOT gz-msgs10_FOUND)
        find_package(gz-msgs9 QUIET)
        if(gz-msgs9_FOUND)
            set(GZ_MSGS_LIB gz-msgs9::gz-msgs9)
        endif()
    else()
        set(GZ_MSGS_LIB gz-msgs10::gz-msgs10)
    endif()
    add_definitions(-DHAS_GZ_TRANSPORT)
    message(STATUS "GZ transport bulundu - SITL kamera desteği aktif")
else()
    message(STATUS "GZ transport YOK - sadece v4l2 (gerçek kamera) modu")
endif()

file(GLOB QUIRC_SRC third_party/quirc/*.c)

add_executable(TeknofestSwarm
    src/main.cpp
    src/SwarmMember.cpp
    src/SwarmCommander.cpp
    src/VisionSystem.cpp
    ${QUIRC_SRC}
)

target_include_directories(TeknofestSwarm PRIVATE
    include
    third_party/quirc
)

target_link_libraries(TeknofestSwarm
    MAVSDK::mavsdk
    Eigen3::Eigen
    ${OpenCV_LIBS}
)

if(gz-transport13_FOUND)
    target_link_libraries(TeknofestSwarm
        gz-transport13::gz-transport13
        ${GZ_MSGS_LIB}
    )
endif()

# config klasörünü build yanına kopyala
file(COPY ${CMAKE_SOURCE_DIR}/config DESTINATION ${CMAKE_BINARY_DIR})