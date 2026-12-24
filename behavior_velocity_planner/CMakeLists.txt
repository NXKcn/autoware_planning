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

set(RUNNABLE_NAME "behavior_velocity_planner")
set(MOTION_VELOCITY_SMOOTHER_DIR "${PROJECT_ROOT}/applications/planning/motion_velocity_smoother")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(${RUNNABLE_NAME} SHARED)

    
# )
# set_target_properties(${RUNNABLE_NAME} PROPERTIES CXX_VISIBILITY_PRESET hidden)
set_target_properties(${RUNNABLE_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)


file(GLOB_RECURSE SRC_CPPS 
    src/*.cc

    src/scene_module/*.cc
    # debug use only #
    # src/scene_module/crosswalk/*.cc
    # src/scene_module/intersection/*.cc
    # src/scene_module/blind_spot/*.cc
    # src/scene_module/detection_area/*.cc
    # src/scene_module/traffic_light/*.cc
    # src/scene_module/virtual_traffic_light/*.cc
    # src/scene_module/no_stopping_area/*.cc
    # src/scene_module/stop_line/*.cc
    # src/scene_module/occlusion_spot/*.cc
    # src/scene_module/run_out/*.cc

    src/utilization/*.cc
    src/module_utils/SceneModuleManagerInterface/*.cc
    src/module_utils/CompareMapFilteredPointCloudModule/*.cc
    src/module_utils/RunOutDebugModule/*.cc
    src/module_utils/TrafficLightStateModule/*.cc
)

target_sources(${RUNNABLE_NAME}
    PRIVATE ${SRC_CPPS}
)

target_include_directories(${RUNNABLE_NAME}
    PRIVATE include
    PRIVATE include/module_utils/SceneModuleManagerInterface
    PRIVATE include/module_utils/CompareMapFilteredPointCloudModule
    PRIVATE include/module_utils/RunOutDebugModule
    PRIVATE include/module_utils/TrafficLightStateModule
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

    add_executable(TEST_behavior_velocity_planner_utilities 
        test/src/test_state_machine.cc
        test/src/test_arc_lane_util.cc
        test/src/test_utilization.cc
    )
    target_include_directories(TEST_behavior_velocity_planner_utilities
        PRIVATE 
            include
    )
    target_link_libraries(TEST_behavior_velocity_planner_utilities
        PRIVATE
            ${RUNNABLE_NAME}
            gtest
            gtest_main
            gmock_shared
    )

    add_executable(TEST_behavior_velocity_planner_occlusion_spot_utils 
        test/src/test_occlusion_spot_utils.cc
        test/src/test_risk_predictive_braking.cc
        test/src/test_grid_utils.cc
    )
    target_include_directories(TEST_behavior_velocity_planner_occlusion_spot_utils
        PRIVATE 
            include
    )
    target_link_libraries(TEST_behavior_velocity_planner_occlusion_spot_utils
        PRIVATE
            ${RUNNABLE_NAME}
            gtest
            gtest_main
            gmock_shared
    )

    add_test(NAME TEST_behavior_velocity_planner_utilities COMMAND TEST_behavior_velocity_planner_utilities)
    add_test(NAME TEST_behavior_velocity_planner_occlusion_spot_utils COMMAND TEST_behavior_velocity_planner_occlusion_spot_utils)
endif()

install(
    TARGETS ${RUNNABLE_NAME}
    DESTINATION ${PROJECT_INSTALL_TARGET_DIR}/${LOADER}/lib
    COMPONENT dev
)
