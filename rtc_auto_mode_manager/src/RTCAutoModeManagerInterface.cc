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

#include "RTCAutoModeManagerInterface.h"


namespace wch_design
{
namespace planning
{

RTCAutoModeManagerInterface::RTCAutoModeManagerInterface(exec::Runnable& runnable, const std::string& module_name, const bool& default_enable)
: RTCAutoModeManagerInterfaceBase(runnable, module_name, default_enable)
{
    std::cout << "module: " << module_name << " RTCAutoModeManagerInterface constructor" << std::endl;
}

//Call it once when the runnable start this module
bool RTCAutoModeManagerInterface::startup()
{
    std::cout << "RTCAutoModeManagerInterface startup" << std::endl;
    auto ret = RTCAutoModeManagerInterfaceBase::startup();
    if (!ret)
    {
        ErrorLog("RTCAutoModeManagerInterface module startup failure !");
        return false;
    }

    return true;
}



}
}