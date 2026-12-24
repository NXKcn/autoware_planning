# Copyright 2025 AutoCore
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# runnable so of application

set(RUNNABLE_NAME "RTCAutoModeManagerNode")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(${BUILD_ARCH} STREQUAL "x86_64")
  set(3rdLIbs_ROOT /opt/wch_3rd_libs/3rdLibs/x86_64)
elseif(${BUILD_ARCH} STREQUAL "aarch64")
  set(3rdLIbs_ROOT /opt/wch_3rd_libs/3rdLibs/aarch64)
endif()

list(APPEND CMAKE_PREFIX_PATH /${3rdLIbs_ROOT}/galactic/opt/yaml_cpp_vendor/lib/cmake/yaml-cpp/)
find_package(yaml-cpp REQUIRED)

add_library(${RUNNABLE_NAME} SHARED)
# set_target_properties(${RUNNABLE_NAME} PROPERTIES CXX_VISIBILITY_PRESET hidden)
set_target_properties(${RUNNABLE_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

file(GLOB_RECURSE SRC_CPPS src/*.cc)

target_sources(${RUNNABLE_NAME}
    PRIVATE ${SRC_CPPS}
)

target_include_directories(${RUNNABLE_NAME}
    PRIVATE include
)


target_link_libraries(${RUNNABLE_NAME}
    PRIVATE AutoCoreSDK::acfwrte
    ${YAML_CPP_LIBRARIES}
)




target_link_directories(${RUNNABLE_NAME}
    PRIVATE ${ACOS_SDK_LIBDIR}
)

install(
    TARGETS ${RUNNABLE_NAME}
    DESTINATION ${PROJECT_INSTALL_TARGET_DIR}/${LOADER}/lib
    COMPONENT dev
)

install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/config/
    DESTINATION ${PROJECT_INSTALL_TARGET_DIR}/${LOADER}/conf/rtc_auto_mode_manager
    FILES_MATCHING 
        PATTERN "rtc_auto_mode_manager.param.yaml"
)