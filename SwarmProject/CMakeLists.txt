cmake_minimum_required(VERSION 3.10)
project(TeknofestSwarm)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Bağımlılıkları bul
find_package(MAVSDK REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)

include_directories(
    include
    ${EIGEN3_INCLUDE_DIR}
    ${OpenCV_INCLUDE_DIRS}
    ${MAVSDK_INCLUDE_DIRS}
)

set(SOURCE_FILES
    src/main.cpp
    src/SwarmCommander.cpp
    # Şimdilik hata almamak için var olanları ekle, yoksa burayı yorumda tut
)

add_executable(${PROJECT_NAME} ${SOURCE_FILES})

# MAVSDK modern sürümlerde tüm pluginler ana kütüphanenin içindedir.
# Ayrı ayrı linklemeye çalışmak hata verdirebilir.
target_link_libraries(${PROJECT_NAME}
   ${MAVSDK_LIBRARIES}     # Bunu mavsdk::mavsdk yerine yaz
    ${OpenCV_LIBS}
    Eigen3::Eigen
)