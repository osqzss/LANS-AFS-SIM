cmake_minimum_required(VERSION 3.16)
project(bladeplayer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(Threads REQUIRED)

# libbladeRF: its CMake package if installed (Linux and Windows), otherwise
# pkg-config (Linux). On Windows, point CMAKE_PREFIX_PATH at the libbladeRF
# install directory (e.g. C:/Program Files/bladeRF).
find_package(bladeRF CONFIG QUIET)
add_executable(bladeplayer bladeplayer.cpp)
if(bladeRF_FOUND)
  message(STATUS "libbladeRF: CMake package in ${bladeRF_DIR}")
  target_include_directories(bladeplayer PRIVATE ${libbladeRF_INCLUDE_DIRS})
  target_link_libraries(bladeplayer PRIVATE ${libbladeRF_LIBRARIES})
else()
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(LIBBLADERF REQUIRED IMPORTED_TARGET libbladeRF)
  message(STATUS "libbladeRF: pkg-config ${LIBBLADERF_VERSION}")
  target_link_libraries(bladeplayer PRIVATE PkgConfig::LIBBLADERF)
endif()
target_link_libraries(bladeplayer PRIVATE Threads::Threads)

if(MSVC)
  target_compile_options(bladeplayer PRIVATE /W4)
  target_compile_definitions(bladeplayer PRIVATE _CRT_SECURE_NO_WARNINGS)
else()
  target_compile_options(bladeplayer PRIVATE -Wall -Wextra)
endif()

install(TARGETS bladeplayer RUNTIME DESTINATION bin)
