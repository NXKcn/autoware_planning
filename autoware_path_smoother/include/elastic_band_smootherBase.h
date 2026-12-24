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
#include "autoware_planning_msgs_ros2_event.h"
#include "nav_msgs_ros2_event.h"
#include "autoware_internal_debug_msgs_ros2_event.h"

using namespace acfw::rte;


#define SOA_CALLBACK_DECLARE_FOR_ELASTIC_BAND_SMOOTHER() \
    void onTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initTrajPub() override; \
    void onPathPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPathPub() override; \
    void onPathSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onPathSubEvent(const core::ContextInfo& ctx, const ACRT::autoware_planning_msgs::msg::Path* event) override; \
    bool initPathSub() override; \
    void onOdometrySubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onOdometrySubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event) override; \
    bool initOdometrySub() override;\
    void onDebugCalculationTimeStrPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugCalculationTimeStrPub() override; \
    void onDebugCalculationTimeFloatPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugCalculationTimeFloatPub() override; \
    void onDebugExtendedTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugExtendedTrajPub() override;


namespace wch_design
{
namespace planning
{

class Elastic_band_smootherBase : public exec::Runnable
{
public:
    using Runnable::Runnable;

    Elastic_band_smootherBase(RunnableId runnableId, std::string runnableConfig);
    ~Elastic_band_smootherBase() noexcept;

    virtual bool init() noexcept override;

protected:
    virtual void onTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initTrajPub();
    virtual void onPathPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPathPub();
    virtual void onPathSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onPathSubEvent(const core::ContextInfo& ctx, const ACRT::autoware_planning_msgs::msg::Path* event);
    virtual bool initPathSub();
    virtual void onOdometrySubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onOdometrySubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event);
    virtual bool initOdometrySub();
    virtual void onDebugCalculationTimeStrPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugCalculationTimeStrPub();
    virtual void onDebugCalculationTimeFloatPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugCalculationTimeFloatPub();
    virtual void onDebugExtendedTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugExtendedTrajPub();

protected:
    comm::SOAService<ACRT::autoware_planning_msgs::msg::TrajectoryProvider> m_traj_pub_Provider;
    comm::SOAService<ACRT::autoware_planning_msgs::msg::PathProvider> m_path_pub_Provider;
    comm::SOAService<ACRT::autoware_planning_msgs::msg::PathConsumer> m_path_sub_Consumer;
    comm::SOAService<ACRT::nav_msgs::msg::OdometryConsumer> m_odometry_sub_Consumer;
    comm::SOAService<ACRT::autoware_internal_debug_msgs::msg::StringStampedProvider> m_debug_calculation_time_str_pub_Provider;
    comm::SOAService<ACRT::autoware_internal_debug_msgs::msg::Float64StampedProvider> m_debug_calculation_time_float_pub_Provider;
    comm::SOAService<ACRT::autoware_planning_msgs::msg::TrajectoryProvider> m_debug_extended_traj_pub_Provider;
};


}
}