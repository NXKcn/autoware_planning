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

// NOTICE !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
// Do not change me, it will be automatically replaced by updating
// !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!

#pragma once

#include <chrono>
#include <memory>
#include "acfw/rte/exec/Runnable.h"
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/comm/SOAService.h"
#include "acfw/rte/core/ContextInfo.h"
#include "acfw/rte/module/ConfigurationModule.h"
#include "autoware_auto_planning_msgs_ros2_event.h"
#include "nav_msgs_ros2_event.h"
#include "sensor_msgs_ros2_event.h"
#include "autoware_auto_perception_msgs_ros2_event.h"
#include "autoware_auto_mapping_msgs_ros2_event.h"
#include "visualization_msgs_ros2_event.h"
#include "std_msgs_ros2_event.h"

using namespace acfw::rte;



namespace ACRT {
namespace autoware_auto_planning_msgs {
namespace msg {
class Trajectory;
}
}
}

namespace ACRT {
namespace autoware_auto_planning_msgs {
namespace msg {
class TrajectoryConsumer;
}
}
}




namespace ACRT {
namespace nav_msgs {
namespace msg {
class OccupancyGrid;
}
}
}

namespace ACRT {
namespace nav_msgs {
namespace msg {
class OccupancyGridConsumer;
}
}
}




namespace ACRT {
namespace sensor_msgs {
namespace msg {
class PointCloud2;
}
}
}

namespace ACRT {
namespace sensor_msgs {
namespace msg {
class PointCloud2Consumer;
}
}
}




namespace ACRT {
namespace autoware_auto_perception_msgs {
namespace msg {
class PredictedObjects;
}
}
}

namespace ACRT {
namespace autoware_auto_perception_msgs {
namespace msg {
class PredictedObjectsConsumer;
}
}
}




namespace ACRT {
namespace autoware_auto_mapping_msgs {
namespace msg {
class HADMapBin;
}
}
}

namespace ACRT {
namespace autoware_auto_mapping_msgs {
namespace msg {
class HADMapBinConsumer;
}
}
}




namespace ACRT {
namespace autoware_auto_planning_msgs {
namespace msg {
class TrajectoryProvider;
}
}
}



namespace ACRT {
namespace visualization_msgs {
namespace msg {
class MarkerArrayProvider;
}
}
}



namespace ACRT {
namespace std_msgs {
namespace msg {
class Int64Provider;
}
}
}



namespace ACRT {
namespace nav_msgs {
namespace msg {
class Odometry;
}
}
}

namespace ACRT {
namespace nav_msgs {
namespace msg {
class OdometryConsumer;
}
}
}




namespace ACRT {
namespace tier4_planning_msgs {
namespace msg {
class VelocityLimitProvider;
}
}
}



namespace ACRT {
namespace tier4_planning_msgs {
namespace msg {
class VelocityLimitClearCommandProvider;
}
}
}



namespace ACRT {
namespace tier4_v2x_msgs {
namespace msg {
class InfrastructureCommandArray;
}
}
}

namespace ACRT {
namespace tier4_v2x_msgs {
namespace msg {
class InfrastructureCommandArrayConsumer;
}
}
}



#define SOA_CALLBACK_DECLARE_FOR_OBSTACLE_VELOCITY_LIMITER() \
    void onSubTrajectoryState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubTrajectoryEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event) override; \
    bool initSubTrajectory() override; \
    void onSubOccupancyGridState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubOccupancyGridEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::OccupancyGrid* event) override; \
    bool initSubOccupancyGrid() override; \
    void onSubPointcloudState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubPointcloudEvent(const core::ContextInfo& ctx, const ACRT::sensor_msgs::msg::PointCloud2* event) override; \
    bool initSubPointcloud() override; \
    void onSubObjectsState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubObjectsEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event) override; \
    bool initSubObjects() override; \
    void onMapSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onMapSubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event) override; \
    bool initMapSub() override; \
    void onPubTrajectoryState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPubTrajectory() override; \
    void onPubDebugMarkersState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPubDebugMarkers() override; \
    void onPubRuntimeState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPubRuntime() override; \
    void onSubOdomState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubOdomEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event) override; \
    bool initSubOdom() override; \
    void onPubVelLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPubVelLimit() override; \
    void onPubClearVelLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPubClearVelLimit() override; \
    void onSubCommandState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubCommandEvent(const core::ContextInfo& ctx, const ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArray* event) override; \
    bool initSubCommand() override;


namespace wch_design
{
namespace planning
{

class Obstacle_velocity_limiterBase : public exec::Runnable
{
public:
    using Runnable::Runnable;

    Obstacle_velocity_limiterBase(RunnableId runnableId, std::string runnableConfig);
    ~Obstacle_velocity_limiterBase() noexcept;

    virtual bool init() noexcept override;

protected:
    virtual void onSubTrajectoryState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubTrajectoryEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event);
    virtual bool initSubTrajectory();
    virtual void onSubOccupancyGridState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubOccupancyGridEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::OccupancyGrid* event);
    virtual bool initSubOccupancyGrid();
    virtual void onSubPointcloudState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubPointcloudEvent(const core::ContextInfo& ctx, const ACRT::sensor_msgs::msg::PointCloud2* event);
    virtual bool initSubPointcloud();
    virtual void onSubObjectsState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubObjectsEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event);
    virtual bool initSubObjects();
    virtual void onMapSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onMapSubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event);
    virtual bool initMapSub();
    virtual void onPubTrajectoryState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPubTrajectory();
    virtual void onPubDebugMarkersState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPubDebugMarkers();
    virtual void onPubRuntimeState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPubRuntime();
    virtual void onSubOdomState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubOdomEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event);
    virtual bool initSubOdom();
    virtual void onPubVelLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPubVelLimit();
    virtual void onPubClearVelLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPubClearVelLimit();
    virtual void onSubCommandState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubCommandEvent(const core::ContextInfo& ctx, const ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArray* event);
    virtual bool initSubCommand();

protected:
    std::unique_ptr<comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer>> m_sub_trajectory_Consumer;
    std::unique_ptr<comm::SOAService<ACRT::nav_msgs::msg::OccupancyGridConsumer>> m_sub_occupancy_grid_Consumer;
    std::unique_ptr<comm::SOAService<ACRT::sensor_msgs::msg::PointCloud2Consumer>> m_sub_pointcloud_Consumer;
    std::unique_ptr<comm::SOAService<ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer>> m_sub_objects_Consumer;
    std::unique_ptr<comm::SOAService<ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer>> m_map_sub_Consumer;
    std::unique_ptr<comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider>> m_pub_trajectory_Provider;
    std::unique_ptr<comm::SOAService<ACRT::visualization_msgs::msg::MarkerArrayProvider>> m_pub_debug_markers_Provider;
    std::unique_ptr<comm::SOAService<ACRT::std_msgs::msg::Int64Provider>> m_pub_runtime_Provider;
    std::unique_ptr<comm::SOAService<ACRT::nav_msgs::msg::OdometryConsumer>> m_sub_odom_Consumer;
    std::unique_ptr<comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitProvider>> m_pub_vel_limit_Provider;
    std::unique_ptr<comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider>> m_pub_clear_vel_limit_Provider;
    std::unique_ptr<comm::SOAService<ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArrayConsumer>> m_sub_command_Consumer;
};


}
}
