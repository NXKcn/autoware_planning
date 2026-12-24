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

#include "CompareMapFilteredPointCloud.h"
#include <iostream>


namespace wch_design
{
namespace planning
{

//Call it once when the runnable start this module
bool CompareMapFilteredPointCloud::startup()
{
    auto ret = CompareMapFilteredPointCloudBase::startup();
    if (!ret)
    {
        ErrorLog("CompareMapFilteredPointCloud module startup failure !");
        return false;
    }
    InfoLog("CompareMapFilteredPointCloud module startup success !");
    return true;
}



}
}