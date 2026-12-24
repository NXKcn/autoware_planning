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

set(RUNNABLE_NAME "obstacle_avoidance_planner")

add_library(${RUNNABLE_NAME} SHARED)
# set_target_properties(${RUNNABLE_NAME} PROPERTIES CXX_VISIBILITY_PRESET hidden)
set_target_properties(${RUNNABLE_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

file(GLOB_RECURSE SRC_CPPS 
    src/*.cc
)

# remove the file that is not needed to be compiled
list(REMOVE_ITEM SRC_CPPS "${CMAKE_CURRENT_SOURCE_DIR}/src/vehicle_model/vehicle_model_bicycle_kinematics_no_delay.cc")

target_sources(${RUNNABLE_NAME}
    PRIVATE ${SRC_CPPS}
)

target_include_directories(${RUNNABLE_NAME}
    PRIVATE include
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

# Add test directory
if(BUILD_TESTING)
    message(STATUS "Building tests for ${RUNNABLE_NAME}")
    enable_testing()

    add_executable(TEST_obstacle_avoidance_planner 
        test/test_interpolate2DTrajectoryPoints.cc
    )
    target_include_directories(TEST_obstacle_avoidance_planner
        PRIVATE 
            include
    )
    target_link_libraries(TEST_obstacle_avoidance_planner
        PRIVATE
            ${RUNNABLE_NAME}
            gtest
            gtest_main
            gmock_shared
    )
    add_test(NAME TEST_obstacle_avoidance_planner COMMAND TEST_obstacle_avoidance_planner)
endif()
