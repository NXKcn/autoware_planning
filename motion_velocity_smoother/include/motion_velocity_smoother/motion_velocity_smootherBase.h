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
#include "tier4_planning_msgs_ros2_event.h"
#include "nav_msgs_ros2_event.h"
#include "tier4_debug_msgs_ros2_event.h"
#include "autoware_auto_vehicle_msgs_ros2_event.h"

using namespace acfw::rte;

#define SOA_CALLBACK_DECLARE_FOR_MOTION_VELOCITY_SMOOTHER() \
    void onTrajectoryState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initTrajectory() override; \
    void onOverStopVelocityState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initOverStopVelocity() override; \
    void onCurrentOdometryState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onCurrentOdometryEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event) override; \
    bool initCurrentOdometry() override; \
    void onCurrentTrajectoryState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onCurrentTrajectoryEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event) override; \
    bool initCurrentTrajectory() override; \
    void onExternalVelocityLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onExternalVelocityLimitEvent(const core::ContextInfo& ctx, const ACRT::tier4_planning_msgs::msg::VelocityLimit* event) override; \
    bool initExternalVelocityLimit() override; \
    void onDistToStoplineState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDistToStopline() override; \
    void onTrajectoryRawState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initTrajectoryRaw() override; \
    void onVelocityLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initVelocityLimit() override; \
    void onTrajectoryVelLimState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initTrajectoryVelLim() override; \
    void onTrajectoryLataccFilteredState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initTrajectoryLataccFiltered() override; \
    void onTrajectorySteeringRateLimitedState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initTrajectorySteeringRateLimited() override; \
    void onTrajectoryResampledState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initTrajectoryResampled() override; \
    void onDebugClosestVelocityState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugClosestVelocity() override; \
    void onDebugClosestAccState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugClosestAcc() override; \
    void onDebugClosestJerkState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugClosestJerk() override; \
    void onDebugCalculationTimeState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugCalculationTime() override; \
    void onDebugClosestMaxVelocityState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugClosestMaxVelocity() override; \
    void onForwardFilteredTrajectoryState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initForwardFilteredTrajectory() override; \
    void onBackwardFilteredTrajectoryState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initBackwardFilteredTrajectory() override; \
    void onMergedFilteredTrajectoryState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initMergedFilteredTrajectory() override; \
    void onClosestMergedVelocityState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initClosestMergedVelocity() override; \
    void onTurnSignalPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initTurnSignalPub() override; \
    void onHazardSignalPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initHazardSignalPub() override; \
    void onLaterrPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initLaterrPub() override;


namespace motion_velocity_smoother
{

    class Motion_velocity_smootherBase : public exec::Runnable
    {
    public:
        using Runnable::Runnable;

        ~Motion_velocity_smootherBase() noexcept = default;

        virtual bool init() noexcept override;

    protected:
        virtual void onTrajectoryState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initTrajectory();
        virtual void onOverStopVelocityState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initOverStopVelocity();
        virtual void onCurrentOdometryState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual void onCurrentOdometryEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event);
        virtual bool initCurrentOdometry();
        virtual void onCurrentTrajectoryState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual void onCurrentTrajectoryEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event);
        virtual bool initCurrentTrajectory();
        virtual void onExternalVelocityLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual void onExternalVelocityLimitEvent(const core::ContextInfo& ctx, const ACRT::tier4_planning_msgs::msg::VelocityLimit* event);
        virtual bool initExternalVelocityLimit();
        virtual void onDistToStoplineState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initDistToStopline();
        virtual void onTrajectoryRawState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initTrajectoryRaw();
        virtual void onVelocityLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initVelocityLimit();
        virtual void onTrajectoryVelLimState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initTrajectoryVelLim();
        virtual void onTrajectoryLataccFilteredState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initTrajectoryLataccFiltered();
        virtual void onTrajectorySteeringRateLimitedState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initTrajectorySteeringRateLimited();
        virtual void onTrajectoryResampledState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initTrajectoryResampled();
        virtual void onDebugClosestVelocityState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initDebugClosestVelocity();
        virtual void onDebugClosestAccState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initDebugClosestAcc();
        virtual void onDebugClosestJerkState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initDebugClosestJerk();
        virtual void onDebugCalculationTimeState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initDebugCalculationTime();
        virtual void onDebugClosestMaxVelocityState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initDebugClosestMaxVelocity();
        virtual void onForwardFilteredTrajectoryState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initForwardFilteredTrajectory();
        virtual void onBackwardFilteredTrajectoryState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initBackwardFilteredTrajectory();
        virtual void onMergedFilteredTrajectoryState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initMergedFilteredTrajectory();
        virtual void onClosestMergedVelocityState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initClosestMergedVelocity();
        virtual void onTurnSignalPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initTurnSignalPub();
        virtual void onHazardSignalPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initHazardSignalPub();
        virtual void onLaterrPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
        virtual bool initLaterrPub();

    protected:
        comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_trajectoryProvider;
        comm::SOAService<ACRT::tier4_planning_msgs::msg::StopSpeedExceededProvider> m_over_stop_velocityProvider;
        comm::SOAService<ACRT::nav_msgs::msg::OdometryConsumer> m_current_odometryConsumer;
        comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer> m_current_trajectoryConsumer;
        comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer> m_external_velocity_limitConsumer;
        comm::SOAService<ACRT::tier4_debug_msgs::msg::Float32StampedProvider> m_dist_to_stoplineProvider;
        comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_trajectory_rawProvider;
        comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitProvider> m_velocity_limitProvider;
        comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_trajectory_vel_limProvider;
        comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_trajectory_latacc_filteredProvider;
        comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_trajectory_steering_rate_limitedProvider;
        comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_trajectory_resampledProvider;
        comm::SOAService<ACRT::tier4_debug_msgs::msg::Float32StampedProvider> m_debug_closest_velocityProvider;
        comm::SOAService<ACRT::tier4_debug_msgs::msg::Float32StampedProvider> m_debug_closest_accProvider;
        comm::SOAService<ACRT::tier4_debug_msgs::msg::Float32StampedProvider> m_debug_closest_jerkProvider;
        comm::SOAService<ACRT::tier4_debug_msgs::msg::Float32StampedProvider> m_debug_calculation_timeProvider;
        comm::SOAService<ACRT::tier4_debug_msgs::msg::Float32StampedProvider> m_debug_closest_max_velocityProvider;
        comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_forward_filtered_trajectoryProvider;
        comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_backward_filtered_trajectoryProvider;
        comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_merged_filtered_trajectoryProvider;
        comm::SOAService<ACRT::tier4_debug_msgs::msg::Float32StampedProvider> m_closest_merged_velocityProvider;
        comm::SOAService<ACRT::autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommandProvider> m_turn_signal_pubProvider;
        comm::SOAService<ACRT::autoware_auto_vehicle_msgs::msg::HazardLightsCommandProvider> m_hazard_signal_pubProvider;
        comm::SOAService<ACRT::tier4_debug_msgs::msg::Float32StampedProvider> m_laterr_pubProvider;
    };

}