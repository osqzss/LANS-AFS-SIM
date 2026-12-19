cmake_minimum_required(VERSION 3.16)
project(limengplayer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(Threads REQUIRED)

# LimeSuiteNG: its CMake package if installed (Linux and Windows), otherwise
# pkg-config (Linux). On Windows, point CMAKE_PREFIX_PATH at the LimeSuiteNG
# install directory.
find_package(limesuiteng CONFIG QUIET)
if(limesuiteng_FOUND)
  message(STATUS "LimeSuiteNG: CMake package in ${limesuiteng_DIR}")
  set(LIMESUITENG_TARGET limesuiteng::limesuiteng)
else()
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(LIMESUITENG REQUIRED IMPORTED_TARGET limesuiteng)
  message(STATUS "LimeSuiteNG: pkg-config ${LIMESUITENG_VERSION}")
  set(LIMESUITENG_TARGET PkgConfig::LIMESUITENG)
endif()

add_executable(limengplayer limengplayer.cpp)
target_link_libraries(limengplayer PRIVATE ${LIMESUITENG_TARGET} Threads::Threads)

if(MSVC)
  target_compile_options(limengplayer PRIVATE /W4)
  target_compile_definitions(limengplayer PRIVATE _CRT_SECURE_NO_WARNINGS)
else()
  target_compile_options(limengplayer PRIVATE -Wall -Wextra)
endif()

install(TARGETS limengplayer RUNTIME DESTINATION bin)
