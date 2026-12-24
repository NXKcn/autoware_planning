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

# Loader of application
set(LOADER "planning")

ADD_EXECUTABLE(${LOADER})

TARGET_SOURCES(${LOADER}
    PRIVATE src/main.cc
)

TARGET_LINK_LIBRARIES(${LOADER}
    PRIVATE AutoCoreSDK::acfwrte
)

TARGET_LINK_DIRECTORIES(${LOADER}
    PRIVATE ${ACOS_SDK_LIBDIR}
)

install(
    DIRECTORY package/access package/conf package/manifests package/META-INF
    DESTINATION ${PROJECT_INSTALL_TARGET_DIR}/${LOADER} COMPONENT dev
)

install(
    FILES package/acp.json
    DESTINATION ${PROJECT_INSTALL_TARGET_DIR}/${LOADER} COMPONENT dev
)

install(
    TARGETS ${LOADER}
    DESTINATION ${PROJECT_INSTALL_TARGET_DIR}/${LOADER}/bin
    COMPONENT dev
)

# findAppDepends()
add_subdirectory(rtc_interface)
add_subdirectory(route_handler)
add_subdirectory(freespace_planning_algorithms)
add_subdirectory(mission_planner)
add_subdirectory(behavior_path_planner)
add_subdirectory(motion_velocity_smoother)
add_subdirectory(external_velocity_limit_selector)
add_subdirectory(scenario_selector)
add_subdirectory(rtc_auto_mode_manager)
add_subdirectory(behavior_velocity_planner)
add_subdirectory(obstacle_avoidance_planner)
add_subdirectory(costmap_generator)
add_subdirectory(obstacle_stop_planner)
add_subdirectory(planning_error_monitor)
add_subdirectory(surround_obstacle_checker)
add_subdirectory(obstacle_velocity_limiter)
add_subdirectory(autoware_path_optimizer)
add_subdirectory(freespace_planner)
add_subdirectory(autoware_path_smoother)