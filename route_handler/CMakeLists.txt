cmake_minimum_required(VERSION 3.16)
set(LIB_NAME "route_handler")

include(GNUInstallDirs)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

find_package(AutoCoreSDK REQUIRED)

add_library(${LIB_NAME} SHARED)
set_target_properties(${LIB_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

file(GLOB_RECURSE SRC_CPPS 
    src/*.cc
)
target_sources(${LIB_NAME}
    PRIVATE ${SRC_CPPS}
)

target_include_directories(${LIB_NAME}
  PUBLIC 
    include
    ${3rdLIbs_ROOT}/galactic/include
)

# message(STATUS " ##CMAKE_CURRENT_SOURCE_DIR : ${CMAKE_CURRENT_SOURCE_DIR}")

target_link_directories(${LIB_NAME}
  PUBLIC 
    ${3rdLIbs_ROOT}/galactic/lib/${BUILD_ARCH}-linux-gnu
)

target_link_libraries(${LIB_NAME}
  PUBLIC 
    lanelet2_core
    lanelet2_io
    lanelet2_projection
    lanelet2_routing
    lanelet2_traffic_rules
)

target_link_libraries(${LIB_NAME}
  PRIVATE AutoCoreSDK::acfwrte
)

target_link_directories(${LIB_NAME}
    PRIVATE ${ACOS_SDK_LIBDIR}
)

install(TARGETS ${LIB_NAME}
  DESTINATION ${PROJECT_INSTALL_TARGET_DIR}/${LOADER}/lib
  COMPONENT dev
)
