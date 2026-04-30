cmake_minimum_required(VERSION 3.12)
project(rmcs_aftereffect_visualization)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -std=c11")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++20")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-O2 -Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()
find_package(OpenCV 4.5 REQUIRED)

file(GLOB PROJECT_SOURCES CONFIGURE_DEPENDS
  ${PROJECT_SOURCE_DIR}/src/*.cpp
)

if(PROJECT_SOURCES)
  ament_auto_add_library(
    ${PROJECT_NAME}
    SHARED
    ${PROJECT_SOURCES}
  )

  target_link_libraries(${PROJECT_NAME} ${OpenCV_LIBS})
endif()

pluginlib_export_plugin_description_file(rmcs_executor plugins.xml)

include_directories(${PROJECT_SOURCE_DIR}/include)
include_directories(${PROJECT_SOURCE_DIR}/src)
include_directories(${PROJECT_SOURCE_DIR}/../rmcs_core/src)
include_directories(${OpenCV_INCLUDE_DIRS})

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY data/
  DESTINATION share/${PROJECT_NAME}/data
)

ament_auto_package()
