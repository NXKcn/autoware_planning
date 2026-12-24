// Copyright 2025 AutoCore
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <iostream>

#define RS_ERROR   std::cout << "\033[1m\033[31m"  // bold red
#define RS_WARNING std::cout << "\033[1m\033[33m"  // bold yellow
#define RS_INFO    std::cout << "\033[1m\033[32m"  // bold green
#define RS_INFOL   std::cout << "\033[32m"         // green
#define RS_DEBUG   std::cout << "\033[1m\033[36m"  // bold cyan
#define RS_REND    "\033[0m" << std::endl

#define RS_TITLE   std::cout << "\033[1m\033[35m"  // bold magenta
#define RS_MSG     std::cout << "\033[1m\033[37m"  // bold white

