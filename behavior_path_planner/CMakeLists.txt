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
set(RUNNABLE_NAME "behavior_path_planner")

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

find_package(AutoCoreSDK REQUIRED)

add_library(${RUNNABLE_NAME} SHARED)

file(GLOB_RECURSE SRC_CPPS 
    src/*.cc
    src/module_utils/*.cc
    src/scene_module/*.cc
    src/scene_module/avoidance/*.cc
    src/scene_module/deviation_recovery/*.cc
    src/scene_module/lane_change/*.cc
    src/scene_module/lane_following/*.cc
    src/scene_module/pull_out/*.cc
    src/scene_module/pull_over/*.cc
    src/scene_module/side_shift/*.cc
    src/scene_module/utils/*.cc
    src/lane_departure_checker/*.cc
)

target_sources(${RUNNABLE_NAME}
    PRIVATE ${SRC_CPPS}
)

# message(STATUS "CMAKE_CURRENT_SOURCE_DIR : ${CMAKE_CURRENT_SOURCE_DIR}")

target_include_directories(${RUNNABLE_NAME}
    PRIVATE 
        include
        include/behavior_path_planner
        include/behavior_path_planner/scene_module
        include/behavior_path_planner/scene_module/avoidance
        include/behavior_path_planner/scene_module/deviation_recovery
        include/behavior_path_planner/scene_module/lane_change
        include/behavior_path_planner/scene_module/lane_following
        include/behavior_path_planner/scene_module/pull_out
        include/behavior_path_planner/scene_module/pull_over
        include/behavior_path_planner/scene_module/side_shift
        include/behavior_path_planner/scene_module/utils
        include/behavior_path_planner/util
        include/module_utils
        include/lane_departure_checker/
        include/lane_departure_checker/util
        ${3rdLIbs_ROOT}/galactic/include
)

target_link_directories(${RUNNABLE_NAME}
    PRIVATE 
        ${3rdLIbs_ROOT}/galactic/lib
)

target_link_libraries(${RUNNABLE_NAME}
    PRIVATE 
        behaviortree_cpp_v3
)

target_link_libraries(${RUNNABLE_NAME}
    PRIVATE AutoCoreSDK::acfwrte
)

target_link_directories(${RUNNABLE_NAME}
    PRIVATE ${ACOS_SDK_LIBDIR}
)

if(BUILD_TESTING)
    message(STATUS "Building tests for ${RUNNABLE_NAME}")
    enable_testing()

    add_executable(TEST_behavior_path_planner_utilities 
        test/input.cc
        test/test_utilities.cc
    )
    target_include_directories(TEST_behavior_path_planner_utilities
        PRIVATE 
            include
            test
    )
    target_link_libraries(TEST_behavior_path_planner_utilities
        PRIVATE
            ${RUNNABLE_NAME}
            gtest
            gtest_main
            gmock_shared
    )

    add_executable(TEST_behavior_path_planner_avoidance_module 
        test/test_avoidance_utils.cc
    )
    target_include_directories(TEST_behavior_path_planner_avoidance_module
        PRIVATE 
            include
            test
    )
    target_link_libraries(TEST_behavior_path_planner_avoidance_module
        PRIVATE
            ${RUNNABLE_NAME}
            gtest
            gtest_main
            gmock_shared
    )

    add_executable(TEST_behavior_path_planner_turn_signal
        test/test_turn_signal.cc
    )
    target_include_directories(TEST_behavior_path_planner_turn_signal
        PRIVATE 
            include
            test
    )
    target_link_libraries(TEST_behavior_path_planner_turn_signal
        PRIVATE
            ${RUNNABLE_NAME}
            gtest
            gtest_main
            gmock_shared
    )
    add_test(NAME TEST_behavior_path_planner_utilities COMMAND TEST_behavior_path_planner_utilities)
    add_test(NAME TEST_behavior_path_planner_avoidance_module COMMAND TEST_behavior_path_planner_avoidance_module)
    add_test(NAME TEST_behavior_path_planner_turn_signal COMMAND TEST_behavior_path_planner_turn_signal)
endif()

install(
    TARGETS ${RUNNABLE_NAME}
    DESTINATION ${PROJECT_INSTALL_TARGET_DIR}/${LOADER}/lib
    COMPONENT dev
)

install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/config/
    DESTINATION ${PROJECT_INSTALL_TARGET_DIR}/${LOADER}/conf/behavior_path_planner
    FILES_MATCHING 
        PATTERN "behavior_path_planner_tree.xml"
)
