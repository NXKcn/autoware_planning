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

#include "CompareMapFilteredPointCloudBase.h"
#include "scene_module/run_out/dynamic_obstacle.h"
#include "transform_frame_ac/tf2_acos/transform_listener.h"

using namespace acfw::rte;
using behavior_velocity_planner::DynamicObstacleData;
using behavior_velocity_planner::DynamicObstacleParam;

namespace wch_design
{
namespace planning
{

class CompareMapFilteredPointCloud : public CompareMapFilteredPointCloudBase
{
public:
    using CompareMapFilteredPointCloudBase::CompareMapFilteredPointCloudBase;
    CompareMapFilteredPointCloud(exec::Runnable& r, DynamicObstacleData& dynamic_obstacle_data, DynamicObstacleParam& param)
    : CompareMapFilteredPointCloudBase(r), dynamic_obstacle_data_(dynamic_obstacle_data), param_(param) {
        tf2_listener_ = r.startModule<tf2_acos::TransformListener>();
        if (tf2_listener_ == nullptr)
        {
            ErrorLog("[CompareMapFilteredPointCloud Module]: start tf2_listener_ error");
        }
    };

    ~CompareMapFilteredPointCloud() noexcept = default;

public:
    bool startup() override;

private:
    // Do not change the macro! It's the soa callbacks declare.
    SOA_CALLBACK_DECLARE_FOR_COMPAREMAPFILTEREDPOINTCLOUD()

private:
    DynamicObstacleData& dynamic_obstacle_data_;
    tf2_acos::TransformListener* tf2_listener_ = nullptr;
    // mutex for dynamic_obstacle_data_
    std::mutex mutex_;
    // dynamic obstacle parameters
    DynamicObstacleParam& param_;
};

}
}