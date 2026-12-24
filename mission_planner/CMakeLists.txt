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
set(RUNNABLE_NAME "mission_planner")

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

find_package(AutoCoreSDK REQUIRED)

add_library(${RUNNABLE_NAME} SHARED)
set_target_properties(${LIB_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

file(GLOB_RECURSE SRC_CPPS 
    src/*.cc
    src/goal_pose_visualizer/*.cc
    src/lanelet2_plugins/*.cc
    src/mission_planner/*.cc)

target_sources(${RUNNABLE_NAME}
    PRIVATE ${SRC_CPPS}
)

target_include_directories(${RUNNABLE_NAME}
    PRIVATE 
        include
        src/goal_pose_visualizer
        src/lanelet2_plugins
        src/mission_planner
        ${3rdLIbs_ROOT}/galactic/include
)

target_link_directories(${RUNNABLE_NAME}
    PRIVATE 
    ${3rdLIbs_ROOT}/galactic/lib
)

target_link_libraries(${RUNNABLE_NAME}
    PRIVATE AutoCoreSDK::acfwrte
)

target_link_directories(${RUNNABLE_NAME}
    PRIVATE ${ACOS_SDK_LIBDIR}
)

install(
    TARGETS ${RUNNABLE_NAME}
    DESTINATION ${PROJECT_INSTALL_TARGET_DIR}/${LOADER}/lib
    COMPONENT dev
)
