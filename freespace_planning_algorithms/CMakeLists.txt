cmake_minimum_required(VERSION 3.16)
set(LIB_NAME "freespace_planning_algorithms")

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
