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
#include "nav_msgs_ros2_event.h"
#include "autoware_auto_perception_msgs_ros2_event.h"
#include "sensor_msgs_ros2_event.h"
#include "tier4_planning_msgs_ros2_event.h"
#include "diagnostic_msgs_ros2_event.h"

using namespace acfw::rte;


#define SOA_CALLBACK_DECLARE_FOR_SURROUND_OBSTACLE_CHECKER() \
    void onOdomSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onOdomSubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event) override; \
    bool initOdomSub() override; \
    void onObjectsSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onObjectsSubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event) override; \
    bool initObjectsSub() override; \
    void onPointcloudSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onPointcloudSubEvent(const core::ContextInfo& ctx, const ACRT::sensor_msgs::msg::PointCloud2* event) override; \
    bool initPointcloudSub() override; \
    void onClearVelocityLimitPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initClearVelocityLimitPub() override; \
    void onMaxVelocityCandidatesPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initMaxVelocityCandidatesPub() override; \
    void onNoStartReasonPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initNoStartReasonPub() override;


namespace wch_design
{
namespace planning
{

class Surround_obstacle_checkerBase : public exec::Runnable
{
public:
    using Runnable::Runnable;

    Surround_obstacle_checkerBase(RunnableId runnableId, std::string runnableConfig);
    ~Surround_obstacle_checkerBase() noexcept;

    virtual bool init() noexcept override;

protected:
    virtual void onOdomSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onOdomSubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event);
    virtual bool initOdomSub();
    virtual void onObjectsSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onObjectsSubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event);
    virtual bool initObjectsSub();
    virtual void onPointcloudSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onPointcloudSubEvent(const core::ContextInfo& ctx, const ACRT::sensor_msgs::msg::PointCloud2* event);
    virtual bool initPointcloudSub();
    virtual void onClearVelocityLimitPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initClearVelocityLimitPub();
    virtual void onMaxVelocityCandidatesPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initMaxVelocityCandidatesPub();
    virtual void onNoStartReasonPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initNoStartReasonPub();

protected:
    comm::SOAService<ACRT::nav_msgs::msg::OdometryConsumer> m_odom_subConsumer;
    comm::SOAService<ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer> m_objects_subConsumer;
    comm::SOAService<ACRT::sensor_msgs::msg::PointCloud2Consumer> m_pointcloud_subConsumer;
    comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider> m_clear_velocity_limit_pubProvider;
    comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitProvider> m_max_velocity_candidates_pubProvider;
    comm::SOAService<ACRT::diagnostic_msgs::msg::DiagnosticStatusProvider> m_no_start_reason_pubProvider;
};


}
}