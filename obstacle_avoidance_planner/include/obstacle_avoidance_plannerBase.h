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
#include "autoware_auto_planning_msgs_ros2_event.h"
#include "visualization_msgs_ros2_event.h"
#include "nav_msgs_ros2_event.h"
#include "tier4_debug_msgs_ros2_event.h"
#include "autoware_auto_perception_msgs_ros2_event.h"
#include "tier4_planning_msgs_ros2_event.h"

using namespace acfw::rte;

#define SOA_CALLBACK_DECLARE_FOR_OBSTACLE_AVOIDANCE_PLANNER() \
    void onTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initTrajPub() override; \
    void onDebugEbTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugEbTrajPub() override; \
    void onDebugExtendedFixedTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugExtendedFixedTrajPub() override; \
    void onDebugExtendedNonFixedTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugExtendedNonFixedTrajPub() override; \
    void onDebugMptFixedTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugMptFixedTrajPub() override; \
    void onDebugMptRefTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugMptRefTrajPub() override; \
    void onDebugMptTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugMptTrajPub() override; \
    void onDebugMarkersPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugMarkersPub() override; \
    void onDebugWallMarkersPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugWallMarkersPub() override; \
    void onDebugClearanceMapPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugClearanceMapPub() override; \
    void onDebugObjectClearanceMapPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugObjectClearanceMapPub() override; \
    void onDebugAreaWithObjectsPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugAreaWithObjectsPub() override; \
    void onDebugMsgPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugMsgPub() override; \
    void onPathSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onPathSubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_planning_msgs::msg::Path* event) override; \
    bool initPathSub() override; \
    void onOdomSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onOdomSubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event) override; \
    bool initOdomSub() override; \
    void onObjectsSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onObjectsSubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event) override; \
    bool initObjectsSub() override; \
    void onIsAvoidanceSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onIsAvoidanceSubEvent(const core::ContextInfo& ctx, const ACRT::tier4_planning_msgs::msg::EnableAvoidance* event) override; \
    bool initIsAvoidanceSub() override;


namespace wch_design
{
namespace planning
{

class Obstacle_avoidance_plannerBase : public exec::Runnable
{
public:
    using Runnable::Runnable;

    ~Obstacle_avoidance_plannerBase() noexcept = default;

    virtual bool init() noexcept override;

protected:
    virtual void onTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initTrajPub();
    virtual void onDebugEbTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugEbTrajPub();
    virtual void onDebugExtendedFixedTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugExtendedFixedTrajPub();
    virtual void onDebugExtendedNonFixedTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugExtendedNonFixedTrajPub();
    virtual void onDebugMptFixedTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugMptFixedTrajPub();
    virtual void onDebugMptRefTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugMptRefTrajPub();
    virtual void onDebugMptTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugMptTrajPub();
    virtual void onDebugMarkersPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugMarkersPub();
    virtual void onDebugWallMarkersPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugWallMarkersPub();
    virtual void onDebugClearanceMapPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugClearanceMapPub();
    virtual void onDebugObjectClearanceMapPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugObjectClearanceMapPub();
    virtual void onDebugAreaWithObjectsPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugAreaWithObjectsPub();
    virtual void onDebugMsgPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugMsgPub();
    virtual void onPathSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onPathSubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_planning_msgs::msg::Path* event);
    virtual bool initPathSub();
    virtual void onOdomSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onOdomSubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event);
    virtual bool initOdomSub();
    virtual void onObjectsSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onObjectsSubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event);
    virtual bool initObjectsSub();
    virtual void onIsAvoidanceSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onIsAvoidanceSubEvent(const core::ContextInfo& ctx, const ACRT::tier4_planning_msgs::msg::EnableAvoidance* event);
    virtual bool initIsAvoidanceSub();

protected:
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_traj_pubProvider;
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_debug_eb_traj_pubProvider;
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_debug_extended_fixed_traj_pubProvider;
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_debug_extended_non_fixed_traj_pubProvider;
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_debug_mpt_fixed_traj_pubProvider;
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_debug_mpt_ref_traj_pubProvider;
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_debug_mpt_traj_pubProvider;
    comm::SOAService<ACRT::visualization_msgs::msg::MarkerArrayProvider> m_debug_markers_pubProvider;
    comm::SOAService<ACRT::visualization_msgs::msg::MarkerArrayProvider> m_debug_wall_markers_pubProvider;
    comm::SOAService<ACRT::nav_msgs::msg::OccupancyGridProvider> m_debug_clearance_map_pubProvider;
    comm::SOAService<ACRT::nav_msgs::msg::OccupancyGridProvider> m_debug_object_clearance_map_pubProvider;
    comm::SOAService<ACRT::nav_msgs::msg::OccupancyGridProvider> m_debug_area_with_objects_pubProvider;
    comm::SOAService<ACRT::tier4_debug_msgs::msg::StringStampedProvider> m_debug_msg_pubProvider;
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::PathConsumer> m_path_subConsumer;
    comm::SOAService<ACRT::nav_msgs::msg::OdometryConsumer> m_odom_subConsumer;
    comm::SOAService<ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer> m_objects_subConsumer;
    comm::SOAService<ACRT::tier4_planning_msgs::msg::EnableAvoidanceConsumer> m_is_avoidance_subConsumer;
};


}
}