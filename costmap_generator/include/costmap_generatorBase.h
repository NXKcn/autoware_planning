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
#include "acfw/rte/exec/Runnable.h"
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/comm/SOAService.h"
#include "acfw/rte/core/ContextInfo.h"
#include "acfw/rte/module/ConfigurationModule.h"
#include "autoware_auto_perception_msgs_ros2_event.h"
#include "sensor_msgs_ros2_event.h"
#include "tier4_planning_msgs_ros2_event.h"
#include "autoware_auto_mapping_msgs_ros2_event.h"
#include "geometry_msgs_ros2_event.h"
#include "std_msgs_ros2_event.h"
#include "grid_map_msgs_ros2_event.h"
#include "nav_msgs_ros2_event.h"
#include "kq_msgs_ros2_method.h"

using namespace acfw::rte;

#define SOA_CALLBACK_DECLARE_FOR_COSTMAP_GENERATOR() \
    void onObjectssubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onObjectssubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event) override; \
    bool initObjectssub() override; \
    void onPointcloudsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onPointcloudsubEvent(const core::ContextInfo& ctx, const ACRT::sensor_msgs::msg::PointCloud2* event) override; \
    bool initPointcloudsub() override; \
    void onScenariosubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onScenariosubEvent(const core::ContextInfo& ctx, const ACRT::tier4_planning_msgs::msg::Scenario* event) override; \
    bool initScenariosub() override; \
    void onVectormapsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onVectormapsubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event) override; \
    bool initVectormapsub() override; \
    void onGoal2subState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onGoal2subEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event) override; \
    bool initGoal2sub() override; \
    void onIsinlanesubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onIsinlanesubEvent(const core::ContextInfo& ctx, const ACRT::std_msgs::msg::Bool* event) override; \
    bool initIsinlanesub() override; \
    void onCostmappubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initCostmappub() override; \
    void onOccupancygridpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initOccupancygridpub() override;\
    void onOdometrysubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onOdometrysubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event) override; \
    bool initOdometrysub() override; \
    void onObjectsServiceState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onCallMethodObjectsService(const core::ContextInfo& ctx, acfw::cm::Id callRef, const ACRT::kq_msgs::srv::SetObjectCostmapParams* param) override; \
    bool initObjectsService() override; \
    void onClearServiceState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onCallMethodClearService(const core::ContextInfo& ctx, acfw::cm::Id callRef, const ACRT::kq_msgs::srv::ClearObjectCostmapParams* param) override; \
    bool initClearService() override; \
    void onGoalsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onGoalsubEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event) override; \
    bool initGoalsub() override;


namespace planning
{
namespace costmap_generator
{

class Costmap_generatorBase : public exec::Runnable
{
public:
    using Runnable::Runnable;

    ~Costmap_generatorBase() noexcept = default;

    virtual bool init() noexcept override;

protected:
    virtual void onObjectssubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onObjectssubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event);
    virtual bool initObjectssub();
    virtual void onPointcloudsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onPointcloudsubEvent(const core::ContextInfo& ctx, const ACRT::sensor_msgs::msg::PointCloud2* event);
    virtual bool initPointcloudsub();
    virtual void onScenariosubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onScenariosubEvent(const core::ContextInfo& ctx, const ACRT::tier4_planning_msgs::msg::Scenario* event);
    virtual bool initScenariosub();
    virtual void onVectormapsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onVectormapsubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event);
    virtual bool initVectormapsub();
    virtual void onGoal2subState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onGoal2subEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event);
    virtual bool initGoal2sub();
    virtual void onIsinlanesubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onIsinlanesubEvent(const core::ContextInfo& ctx, const ACRT::std_msgs::msg::Bool* event);
    virtual bool initIsinlanesub();
    virtual void onCostmappubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initCostmappub();
    virtual void onOccupancygridpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initOccupancygridpub();
    virtual void onOdometrysubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onOdometrysubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event);
    virtual bool initOdometrysub();
    virtual void onObjectsServiceState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onCallMethodObjectsService(const core::ContextInfo& ctx, acfw::cm::Id callRef, const ACRT::kq_msgs::srv::SetObjectCostmapParams* param);
    virtual bool initObjectsService();
    virtual void onClearServiceState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onCallMethodClearService(const core::ContextInfo& ctx, acfw::cm::Id callRef, const ACRT::kq_msgs::srv::ClearObjectCostmapParams* param);
    virtual bool initClearService();
    virtual void onGoalsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onGoalsubEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event);
    virtual bool initGoalsub();

protected:
    comm::SOAService<ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer> m_objectsSubConsumer;
    comm::SOAService<ACRT::sensor_msgs::msg::PointCloud2Consumer> m_pointCloudSubConsumer;
    comm::SOAService<ACRT::tier4_planning_msgs::msg::ScenarioConsumer> m_scenarioSubConsumer;
    comm::SOAService<ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer> m_vectorMapSubConsumer;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedConsumer> m_goal2SubConsumer;
    comm::SOAService<ACRT::std_msgs::msg::BoolConsumer> m_isInLaneSubConsumer;
    comm::SOAService<ACRT::grid_map_msgs::msg::GridMapProvider> m_costmapPubProvider;
    comm::SOAService<ACRT::nav_msgs::msg::OccupancyGridProvider> m_occupancyGridPubProvider;
    comm::SOAService<ACRT::nav_msgs::msg::OdometryConsumer> m_odometrySubConsumer;
    comm::SOAService<ACRT::kq_msgs::srv::SetObjectCostmapCallee> m_objects_service_Callee;
    comm::SOAService<ACRT::kq_msgs::srv::ClearObjectCostmapCallee> m_clear_service_Callee;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedConsumer> m_goalSubConsumer;
};


}
}