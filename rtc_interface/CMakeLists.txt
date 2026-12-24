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
cmake_minimum_required(VERSION 3.16)
set(LIB_NAME "rtc_interface")


add_library(${LIB_NAME} SHARED)
set_target_properties(${LIB_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

file(GLOB_RECURSE SRC_CPPS src/*.cc)

target_sources(${LIB_NAME}
    PRIVATE ${SRC_CPPS}
)

target_include_directories(${LIB_NAME}
    PUBLIC 
        include
        # ${PROJECT_ROOT}/applications/common/time_utils/include
)



install(
    TARGETS ${LIB_NAME}
    DESTINATION ${PROJECT_INSTALL_TARGET_DIR}/${LOADER}/lib
    COMPONENT dev
)
