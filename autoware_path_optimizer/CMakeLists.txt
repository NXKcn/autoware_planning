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

set(RUNNABLE_NAME "path_optimizer")

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

find_package(AutoCoreSDK REQUIRED)
find_package(AutoCoreCS REQUIRED)

add_library(${RUNNABLE_NAME} SHARED)
set_target_properties(${RUNNABLE_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

file(GLOB_RECURSE SRC_CPPS 
    src/*.cc
    src/utils/*.cc
    src/vehicle_model/*.cc
)

target_sources(${RUNNABLE_NAME}
    PRIVATE ${SRC_CPPS}
)

target_include_directories(${RUNNABLE_NAME}
    PRIVATE 
        include
        include/autoware/path_optimizer
        include/autoware/path_optimizer/utils
        include/autoware/path_optimizer/vehicle_model
)

target_link_libraries(${RUNNABLE_NAME}
    PRIVATE AutoCoreSDK::acfwrte
    PRIVATE AutoCoreCS::accs-client
)

target_link_directories(${RUNNABLE_NAME}
    PRIVATE ${ACOS_SDK_LIBDIR}
)

#if(BUILD_TESTING)
#    message(STATUS "Building tests for ${RUNNABLE_NAME}")
#    enable_testing()
#
#    add_executable(TEST_autoware_path_optimizer_node_interface 
#        test/test_path_optimizer_node_interface.cc
#    )
#    target_include_directories(TEST_autoware_path_optimizer_node_interface
#        PRIVATE 
#            include
#            include/autoware/path_optimizer
#            include/autoware/path_optimizer/utils
#            include/autoware/path_optimizer/vehicle_model
#    )
#    target_link_libraries(TEST_autoware_path_optimizer_node_interface
#        PRIVATE
#            ${RUNNABLE_NAME}
#            gtest
#            gtest_main
#    )
#endif()

install(
    TARGETS ${RUNNABLE_NAME}
    DESTINATION ${PROJECT_INSTALL_TARGET_DIR}/${LOADER}/lib
    COMPONENT dev
)
