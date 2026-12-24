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
#include "acfw/rte/comm/Cm.h"

#include "autoware_auto_perception_msgs_ros2_event.h" 
#include "sensor_msgs_ros2_event.h"
#include "nav_msgs_ros2_event.h"
#include "geometry_msgs_ros2_event.h"
#include "tier4_api_msgs_ros2_event.h"
#include "tier4_planning_msgs_ros2_event.h"
#include "autoware_auto_planning_msgs_ros2_event.h"
#include "diagnostic_msgs_ros2_event.h"
#include "visualization_msgs_ros2_event.h"
#include "autoware_planning_msgs_ros2_event.h" 
#include "autoware_auto_mapping_msgs_ros2_event.h" 
#include "tier4_v2x_msgs_ros2_event.h"  
#include "tier4_system_msgs_ros2_method.h"

using namespace acfw::rte;

#define SOA_CALLBACK_DECLARE_FOR_BEHAVIOR_VELOCITY_PLANNER() \
    void onSubPredictedObjectsState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubPredictedObjectsEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event) override; \
    bool initSubPredictedObjects() override; \
    void onSubNoGroundPointcloudState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubNoGroundPointcloudEvent(const core::ContextInfo& ctx, const ACRT::sensor_msgs::msg::PointCloud2* event) override; \
    bool initSubNoGroundPointcloud() override; \
    void onSubVehicleOdometryState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubVehicleOdometryEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event) override; \
    bool initSubVehicleOdometry() override; \
    void onSubAccelerationState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubAccelerationEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::AccelWithCovarianceStamped* event) override; \
    bool initSubAcceleration() override; \
    void onSubTrafficSignalsState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubTrafficSignalsEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArray* event) override; \
    bool initSubTrafficSignals() override; \
    void onSubExternalCrosswalkStatesState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubExternalCrosswalkStatesEvent(const core::ContextInfo& ctx, const ACRT::tier4_api_msgs::msg::CrosswalkStatus* event) override; \
    bool initSubExternalCrosswalkStates() override; \
    void onSubExternalIntersectionStatesState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubExternalIntersectionStatesEvent(const core::ContextInfo& ctx, const ACRT::tier4_api_msgs::msg::IntersectionStatus* event) override; \
    bool initSubExternalIntersectionStates() override; \
    void onSubExternalVelocityLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubExternalVelocityLimitEvent(const core::ContextInfo& ctx, const ACRT::tier4_planning_msgs::msg::VelocityLimit* event) override; \
    bool initSubExternalVelocityLimit() override; \
    void onSubExternalTrafficSignalsState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubExternalTrafficSignalsEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArray* event) override; \
    bool initSubExternalTrafficSignals() override; \
    void onSubOccupancyGridState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubOccupancyGridEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::OccupancyGrid* event) override; \
    bool initSubOccupancyGrid() override; \
    void onPathPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPathPub() override; \
    void onStopReasonDiagPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initStopReasonDiagPub() override; \
    void onDebugVizPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugVizPub() override; \
    void onHumblePathPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initHumblePathPub() override; \
    void onSubPathWithLaneIdState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubPathWithLaneIdEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_planning_msgs::msg::PathWithLaneId* event) override; \
    bool initSubPathWithLaneId() override; \
    void onSubLaneletMapState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubLaneletMapEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event) override; \
    bool initSubLaneletMap() override; \
    void onSubVirtualTrafficLightStatesState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubVirtualTrafficLightStatesEvent(const core::ContextInfo& ctx, const ACRT::tier4_v2x_msgs::msg::VirtualTrafficLightStateArray* event) override; \
    bool initSubVirtualTrafficLightStates() override; \
    void onPubClearVelLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPubClearVelLimit() override; \
    void onMrmServiceOperationState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onCallMethodMrmServiceOperation(const core::ContextInfo& ctx, acfw::cm::Id callRef, const ACRT::tier4_system_msgs::srv::OperateMrmParams* param) override; \
    bool initMrmServiceOperation() override; \
    void onSubRouteState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubRouteEvent(const core::ContextInfo& ctx, const ACRT::autoware_planning_msgs::msg::LaneletRoute* event) override; \
    bool initSubRoute() override;


namespace wch_design
{
namespace planning
{

class Behavior_velocity_plannerBase : public exec::Runnable
{
public:
    using Runnable::Runnable;

    Behavior_velocity_plannerBase(RunnableId runnableId, std::string runnableConfig);
    ~Behavior_velocity_plannerBase() noexcept;

    virtual bool init() noexcept override;

protected:
    virtual void onSubPredictedObjectsState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubPredictedObjectsEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event);
    virtual bool initSubPredictedObjects();
    virtual void onSubNoGroundPointcloudState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubNoGroundPointcloudEvent(const core::ContextInfo& ctx, const ACRT::sensor_msgs::msg::PointCloud2* event);
    virtual bool initSubNoGroundPointcloud();
    virtual void onSubVehicleOdometryState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubVehicleOdometryEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event);
    virtual bool initSubVehicleOdometry();
    virtual void onSubAccelerationState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubAccelerationEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::AccelWithCovarianceStamped* event);
    virtual bool initSubAcceleration();
    virtual void onSubTrafficSignalsState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubTrafficSignalsEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArray* event);
    virtual bool initSubTrafficSignals();
    virtual void onSubExternalCrosswalkStatesState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubExternalCrosswalkStatesEvent(const core::ContextInfo& ctx, const ACRT::tier4_api_msgs::msg::CrosswalkStatus* event);
    virtual bool initSubExternalCrosswalkStates();
    virtual void onSubExternalIntersectionStatesState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubExternalIntersectionStatesEvent(const core::ContextInfo& ctx, const ACRT::tier4_api_msgs::msg::IntersectionStatus* event);
    virtual bool initSubExternalIntersectionStates();
    virtual void onSubExternalVelocityLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubExternalVelocityLimitEvent(const core::ContextInfo& ctx, const ACRT::tier4_planning_msgs::msg::VelocityLimit* event);
    virtual bool initSubExternalVelocityLimit();
    virtual void onSubExternalTrafficSignalsState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubExternalTrafficSignalsEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArray* event);
    virtual bool initSubExternalTrafficSignals();
    virtual void onSubOccupancyGridState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubOccupancyGridEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::OccupancyGrid* event);
    virtual bool initSubOccupancyGrid();
    virtual void onPathPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPathPub();
    virtual void onStopReasonDiagPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initStopReasonDiagPub();
    virtual void onDebugVizPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugVizPub();
    virtual void onHumblePathPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initHumblePathPub();
    virtual void onSubPathWithLaneIdState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubPathWithLaneIdEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_planning_msgs::msg::PathWithLaneId* event);
    virtual bool initSubPathWithLaneId();
    virtual void onSubLaneletMapState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubLaneletMapEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event);
    virtual bool initSubLaneletMap();
    virtual void onSubVirtualTrafficLightStatesState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubVirtualTrafficLightStatesEvent(const core::ContextInfo& ctx, const ACRT::tier4_v2x_msgs::msg::VirtualTrafficLightStateArray* event);
    virtual bool initSubVirtualTrafficLightStates();
    virtual void onPubClearVelLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPubClearVelLimit();
    virtual void onMrmServiceOperationState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onCallMethodMrmServiceOperation(const core::ContextInfo& ctx, acfw::cm::Id callRef, const ACRT::tier4_system_msgs::srv::OperateMrmParams* param);
    virtual bool initMrmServiceOperation();
    virtual void onSubRouteState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubRouteEvent(const core::ContextInfo& ctx, const ACRT::autoware_planning_msgs::msg::LaneletRoute* event);
    virtual bool initSubRoute();

protected:
    std::unique_ptr<comm::SOAService<ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer>> m_sub_predicted_objectsConsumer;
    std::unique_ptr<comm::SOAService<ACRT::sensor_msgs::msg::PointCloud2Consumer>> m_sub_no_ground_pointcloudConsumer;
    std::unique_ptr<comm::SOAService<ACRT::nav_msgs::msg::OdometryConsumer>> m_sub_vehicle_odometryConsumer;
    std::unique_ptr<comm::SOAService<ACRT::geometry_msgs::msg::AccelWithCovarianceStampedConsumer>> m_sub_accelerationConsumer;
    std::unique_ptr<comm::SOAService<ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArrayConsumer>> m_sub_traffic_signalsConsumer;
    std::unique_ptr<comm::SOAService<ACRT::tier4_api_msgs::msg::CrosswalkStatusConsumer>> m_sub_external_crosswalk_statesConsumer;
    std::unique_ptr<comm::SOAService<ACRT::tier4_api_msgs::msg::IntersectionStatusConsumer>> m_sub_external_intersection_statesConsumer;
    std::unique_ptr<comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer>> m_sub_external_velocity_limitConsumer;
    std::unique_ptr<comm::SOAService<ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArrayConsumer>> m_sub_external_traffic_signalsConsumer;
    std::unique_ptr<comm::SOAService<ACRT::nav_msgs::msg::OccupancyGridConsumer>> m_sub_occupancy_gridConsumer;
    std::unique_ptr<comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::PathProvider>> m_path_pubProvider;
    std::unique_ptr<comm::SOAService<ACRT::diagnostic_msgs::msg::DiagnosticStatusProvider>> m_stop_reason_diag_pubProvider;
    std::unique_ptr<comm::SOAService<ACRT::visualization_msgs::msg::MarkerArrayProvider>> m_debug_viz_pubProvider;
    std::unique_ptr<comm::SOAService<ACRT::autoware_planning_msgs::msg::PathProvider>> m_humble_path_pubProvider;
    std::unique_ptr<comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::PathWithLaneIdConsumer>> m_sub_path_with_lane_idConsumer;
    std::unique_ptr<comm::SOAService<ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer>> m_sub_lanelet_mapConsumer;
    std::unique_ptr<comm::SOAService<ACRT::tier4_v2x_msgs::msg::VirtualTrafficLightStateArrayConsumer>> m_sub_virtual_traffic_light_statesConsumer;
    std::unique_ptr<comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider>> m_pub_clear_vel_limitProvider;
    std::unique_ptr<comm::SOAService<ACRT::autoware_planning_msgs::msg::LaneletRouteConsumer>> m_sub_routeConsumer;
    std::unique_ptr<comm::SOAService<ACRT::tier4_system_msgs::srv::OperateMrmCallee>> m_mrm_service_operationCallee;
};


}
}
