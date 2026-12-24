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

set(RUNNABLE_NAME "external_velocity_limit_selector")



add_library(${RUNNABLE_NAME} SHARED)
set_target_properties(${RUNNABLE_NAME} PROPERTIES CXX_VISIBILITY_PRESET hidden)
set_target_properties(${RUNNABLE_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

file(GLOB_RECURSE SRC_CPPS src/*.cc)

target_sources(${RUNNABLE_NAME}
    PRIVATE ${SRC_CPPS}
)

target_include_directories(${RUNNABLE_NAME}
    PRIVATE include
)


set(INCLUDE_HEADER_DIR_LIST "/opt/autocore/include/userapp")

target_include_directories(${RUNNABLE_NAME}
    PRIVATE ${INCLUDE_HEADER_DIR_LIST}
)

target_link_libraries(${RUNNABLE_NAME}
    PRIVATE AutoCoreSDK::acfwrte
)


set(LINK_LIBRARY_DIR_LIST "/opt/autocore/lib/userapp")

target_link_directories(${RUNNABLE_NAME}
    PRIVATE ${LINK_LIBRARY_DIR_LIST}
)



target_link_directories(${RUNNABLE_NAME}
    PRIVATE ${ACOS_SDK_LIBDIR}
)

install(
    TARGETS ${RUNNABLE_NAME}
    DESTINATION ${PROJECT_INSTALL_TARGET_DIR}/${LOADER}/lib
    COMPONENT dev
)
