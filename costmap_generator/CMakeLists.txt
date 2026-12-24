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

set(RUNNABLE_NAME "costmap_generator")

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

find_package(AutoCoreSDK REQUIRED)
add_library(${RUNNABLE_NAME} SHARED)

file(GLOB_RECURSE SRC_CPPS 
    src/*.cc
    src/costmap_generator/*.cc
)

target_sources(${RUNNABLE_NAME}
    PRIVATE ${SRC_CPPS}
)

target_include_directories(${RUNNABLE_NAME}
    PRIVATE 
        include
        include/costmap_generator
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

    add_executable(TEST_costmap_generator_points_to_costmap 
        test/test_points_to_costmap.cc
    )
    target_include_directories(TEST_costmap_generator_points_to_costmap
        PRIVATE 
            include
            include/costmap_generator
    )
    target_link_libraries(TEST_costmap_generator_points_to_costmap
        PRIVATE
            ${RUNNABLE_NAME}
            gtest
            gtest_main
    )

    add_executable(TEST_costmap_generator_objects_to_costmap 
        test/test_objects_to_costmap.cc 
    )
    target_include_directories(TEST_costmap_generator_objects_to_costmap
        PRIVATE 
            include
            include/costmap_generator
    )
    target_link_libraries(TEST_costmap_generator_objects_to_costmap
        PRIVATE
            ${RUNNABLE_NAME}
            gtest
            gtest_main
    )

    add_test(NAME TEST_costmap_generator_points_to_costmap COMMAND TEST_costmap_generator_points_to_costmap)
    add_test(NAME TEST_costmap_generator_objects_to_costmap COMMAND TEST_costmap_generator_objects_to_costmap)
endif()

install(
    TARGETS ${RUNNABLE_NAME}
    DESTINATION ${PROJECT_INSTALL_TARGET_DIR}/${LOADER}/lib
    COMPONENT dev
)
