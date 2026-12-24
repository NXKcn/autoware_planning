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

set(RUNNABLE_NAME "motion_velocity_smoother")

file(GLOB_RECURSE SRC_CPPS src/*.cc)

add_library(${RUNNABLE_NAME} SHARED ${SRC_CPPS})


if(BUILD_TESTING)
    message(STATUS "Building tests for ${RUNNABLE_NAME}")
    enable_testing()
    
    add_executable(TEST_MOTION_VELOCITY_SMOOTHER_EXE 
      test/test_smoother_functions.cc
    )
    target_include_directories(TEST_MOTION_VELOCITY_SMOOTHER_EXE
        PRIVATE 
            include
            test/include
    )
    target_link_libraries(TEST_MOTION_VELOCITY_SMOOTHER_EXE
        PRIVATE
        ${RUNNABLE_NAME}
            gtest
            gtest_main 
    )
    add_test(NAME TEST_MOTION_VELOCITY_SMOOTHER_EXE COMMAND TEST_MOTION_VELOCITY_SMOOTHER_EXE)
endif()


install(
    TARGETS ${RUNNABLE_NAME}
    DESTINATION ${PROJECT_INSTALL_TARGET_DIR}/${LOADER}/lib
    COMPONENT dev
)
