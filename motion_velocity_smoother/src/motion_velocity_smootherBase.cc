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

#include <chrono>
#include "acfw/rte/exec/Runnable.h"
#include "acfw/rte/services/Logger.h"
#include "motion_velocity_smoother/motion_velocity_smootherBase.h"

namespace motion_velocity_smoother
{

    // Initialize the runnable instance when it starts
    bool Motion_velocity_smootherBase::init() noexcept
    {

        // Initialize the service(autoware_auto_planning_msgs::msg::TrajectoryProvider)
        if (!initTrajectory())
        {
            ErrorLog("failed to init autoware_auto_planning_msgs::msg::TrajectoryProvider");
            return false;
        }
        // Initialize the service(tier4_planning_msgs::msg::StopSpeedExceededProvider)
        if (!initOverStopVelocity())
        {
            ErrorLog("failed to init tier4_planning_msgs::msg::StopSpeedExceededProvider");
            return false;
        }
        // Initialize the service(nav_msgs::msg::OdometryConsumer)
        if (!initCurrentOdometry())
        {
            ErrorLog("failed to init nav_msgs::msg::OdometryConsumer");
            return false;
        }
        // Initialize the service(autoware_auto_planning_msgs::msg::TrajectoryConsumer)
        if (!initCurrentTrajectory())
        {
            ErrorLog("failed to init autoware_auto_planning_msgs::msg::TrajectoryConsumer");
            return false;
        }
        // Initialize the service(tier4_planning_msgs::msg::VelocityLimitConsumer)
        if (!initExternalVelocityLimit())
        {
            ErrorLog("failed to init tier4_planning_msgs::msg::VelocityLimitConsumer");
            return false;
        }
        // Initialize the service(tier4_debug_msgs::msg::Float32StampedProvider)
        if (!initDistToStopline())
        {
            ErrorLog("failed to init tier4_debug_msgs::msg::Float32StampedProvider");
            return false;
        }
        // Initialize the service(autoware_auto_planning_msgs::msg::TrajectoryProvider)
        if (!initTrajectoryRaw())
        {
            ErrorLog("failed to init autoware_auto_planning_msgs::msg::TrajectoryProvider");
            return false;
        }
        // Initialize the service(tier4_planning_msgs::msg::VelocityLimitProvider)
        if (!initVelocityLimit())
        {
            ErrorLog("failed to init tier4_planning_msgs::msg::VelocityLimitProvider");
            return false;
        }
        // Initialize the service(autoware_auto_planning_msgs::msg::TrajectoryProvider)
        if (!initTrajectoryVelLim())
        {
            ErrorLog("failed to init autoware_auto_planning_msgs::msg::TrajectoryProvider");
            return false;
        }
        // Initialize the service(autoware_auto_planning_msgs::msg::TrajectoryProvider)
        if (!initTrajectoryLataccFiltered())
        {
            ErrorLog("failed to init autoware_auto_planning_msgs::msg::TrajectoryProvider");
            return false;
        }
        // Initialize the service(autoware_auto_planning_msgs::msg::TrajectoryProvider)
        if (!initTrajectorySteeringRateLimited())
        {
            ErrorLog("failed to init autoware_auto_planning_msgs::msg::TrajectoryProvider");
            return false;
        }
        // Initialize the service(autoware_auto_planning_msgs::msg::TrajectoryProvider)
        if (!initTrajectoryResampled())
        {
            ErrorLog("failed to init autoware_auto_planning_msgs::msg::TrajectoryProvider");
            return false;
        }
        // Initialize the service(tier4_debug_msgs::msg::Float32StampedProvider)
        if (!initDebugClosestVelocity())
        {
            ErrorLog("failed to init tier4_debug_msgs::msg::Float32StampedProvider");
            return false;
        }
        // Initialize the service(tier4_debug_msgs::msg::Float32StampedProvider)
        if (!initDebugClosestAcc())
        {
            ErrorLog("failed to init tier4_debug_msgs::msg::Float32StampedProvider");
            return false;
        }
        // Initialize the service(tier4_debug_msgs::msg::Float32StampedProvider)
        if (!initDebugClosestJerk())
        {
            ErrorLog("failed to init tier4_debug_msgs::msg::Float32StampedProvider");
            return false;
        }
        // Initialize the service(tier4_debug_msgs::msg::Float32StampedProvider)
        if (!initDebugCalculationTime())
        {
            ErrorLog("failed to init tier4_debug_msgs::msg::Float32StampedProvider");
            return false;
        }
        // Initialize the service(tier4_debug_msgs::msg::Float32StampedProvider)
        if (!initDebugClosestMaxVelocity())
        {
            ErrorLog("failed to init tier4_debug_msgs::msg::Float32StampedProvider");
            return false;
        }
        // Initialize the service(autoware_auto_planning_msgs::msg::TrajectoryProvider)
        if (!initForwardFilteredTrajectory())
        {
            ErrorLog("failed to init autoware_auto_planning_msgs::msg::TrajectoryProvider");
            return false;
        }
        // Initialize the service(autoware_auto_planning_msgs::msg::TrajectoryProvider)
        if (!initBackwardFilteredTrajectory())
        {
            ErrorLog("failed to init autoware_auto_planning_msgs::msg::TrajectoryProvider");
            return false;
        }
        // Initialize the service(autoware_auto_planning_msgs::msg::TrajectoryProvider)
        if (!initMergedFilteredTrajectory())
        {
            ErrorLog("failed to init autoware_auto_planning_msgs::msg::TrajectoryProvider");
            return false;
        }
        // Initialize the service(tier4_debug_msgs::msg::Float32StampedProvider)
        if (!initClosestMergedVelocity())
        {
            ErrorLog("failed to init tier4_debug_msgs::msg::Float32StampedProvider");
            return false;
        }
        //Initialize the service(ACRT::autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommandProvider)
        if (!initTurnSignalPub())
        {
            ErrorLog("failed to init ACRT::autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommandProvider");
            return false;
        }
        //Initialize the service(ACRT::autoware_auto_vehicle_msgs::msg::HazardLightsCommandProvider)
        if (!initHazardSignalPub())
        {
            ErrorLog("failed to init ACRT::autoware_auto_vehicle_msgs::msg::HazardLightsCommandProvider");
            return false;
        }
        //Initialize the service(ACRT::tier4_debug_msgs::msg::Float32StampedProvider)
        if (!initLaterrPub())
        {
            ErrorLog("failed to init ACRT::tier4_debug_msgs::msg::Float32StampedProvider");
            return false;
        }

        // Start the service(autoware_auto_planning_msgs::msg::TrajectoryProvider)
        if (acfw::cm::Result::OK != m_trajectoryProvider.start())
        {
            ErrorLog("failed to start autoware_auto_planning_msgs::msg::TrajectoryProvider");
            return false;
        }
        // Start the service(tier4_planning_msgs::msg::StopSpeedExceededProvider)
        if (acfw::cm::Result::OK != m_over_stop_velocityProvider.start())
        {
            ErrorLog("failed to start tier4_planning_msgs::msg::StopSpeedExceededProvider");
            return false;
        }
        // Start the service(nav_msgs::msg::OdometryConsumer)
        if (acfw::cm::Result::OK != m_current_odometryConsumer.start())
        {
            ErrorLog("failed to start nav_msgs::msg::OdometryConsumer");
            return false;
        }
        // Start the service(autoware_auto_planning_msgs::msg::TrajectoryConsumer)
        if (acfw::cm::Result::OK != m_current_trajectoryConsumer.start())
        {
            ErrorLog("failed to start autoware_auto_planning_msgs::msg::TrajectoryConsumer");
            return false;
        }
        // Start the service(tier4_planning_msgs::msg::VelocityLimitConsumer)
        if (acfw::cm::Result::OK != m_external_velocity_limitConsumer.start())
        {
            ErrorLog("failed to start tier4_planning_msgs::msg::VelocityLimitConsumer");
            return false;
        }
        // Start the service(tier4_debug_msgs::msg::Float32StampedProvider)
        if (acfw::cm::Result::OK != m_dist_to_stoplineProvider.start())
        {
            ErrorLog("failed to start tier4_debug_msgs::msg::Float32StampedProvider");
            return false;
        }
        // Start the service(autoware_auto_planning_msgs::msg::TrajectoryProvider)
        if (acfw::cm::Result::OK != m_trajectory_rawProvider.start())
        {
            ErrorLog("failed to start autoware_auto_planning_msgs::msg::TrajectoryProvider");
            return false;
        }
        // Start the service(tier4_planning_msgs::msg::VelocityLimitProvider)
        if (acfw::cm::Result::OK != m_velocity_limitProvider.start())
        {
            ErrorLog("failed to start tier4_planning_msgs::msg::VelocityLimitProvider");
            return false;
        }
        // Start the service(autoware_auto_planning_msgs::msg::TrajectoryProvider)
        if (acfw::cm::Result::OK != m_trajectory_vel_limProvider.start())
        {
            ErrorLog("failed to start autoware_auto_planning_msgs::msg::TrajectoryProvider");
            return false;
        }
        // Start the service(autoware_auto_planning_msgs::msg::TrajectoryProvider)
        if (acfw::cm::Result::OK != m_trajectory_latacc_filteredProvider.start())
        {
            ErrorLog("failed to start autoware_auto_planning_msgs::msg::TrajectoryProvider");
            return false;
        }
        // Start the service(autoware_auto_planning_msgs::msg::TrajectoryProvider)
        if (acfw::cm::Result::OK != m_trajectory_steering_rate_limitedProvider.start())
        {
            ErrorLog("failed to start autoware_auto_planning_msgs::msg::TrajectoryProvider");
            return false;
        }
        // Start the service(autoware_auto_planning_msgs::msg::TrajectoryProvider)
        if (acfw::cm::Result::OK != m_trajectory_resampledProvider.start())
        {
            ErrorLog("failed to start autoware_auto_planning_msgs::msg::TrajectoryProvider");
            return false;
        }
        // Start the service(tier4_debug_msgs::msg::Float32StampedProvider)
        if (acfw::cm::Result::OK != m_debug_closest_velocityProvider.start())
        {
            ErrorLog("failed to start tier4_debug_msgs::msg::Float32StampedProvider");
            return false;
        }
        // Start the service(tier4_debug_msgs::msg::Float32StampedProvider)
        if (acfw::cm::Result::OK != m_debug_closest_accProvider.start())
        {
            ErrorLog("failed to start tier4_debug_msgs::msg::Float32StampedProvider");
            return false;
        }
        // Start the service(tier4_debug_msgs::msg::Float32StampedProvider)
        if (acfw::cm::Result::OK != m_debug_closest_jerkProvider.start())
        {
            ErrorLog("failed to start tier4_debug_msgs::msg::Float32StampedProvider");
            return false;
        }
        // Start the service(tier4_debug_msgs::msg::Float32StampedProvider)
        if (acfw::cm::Result::OK != m_debug_calculation_timeProvider.start())
        {
            ErrorLog("failed to start tier4_debug_msgs::msg::Float32StampedProvider");
            return false;
        }
        // Start the service(tier4_debug_msgs::msg::Float32StampedProvider)
        if (acfw::cm::Result::OK != m_debug_closest_max_velocityProvider.start())
        {
            ErrorLog("failed to start tier4_debug_msgs::msg::Float32StampedProvider");
            return false;
        }
        // Start the service(autoware_auto_planning_msgs::msg::TrajectoryProvider)
        if (acfw::cm::Result::OK != m_forward_filtered_trajectoryProvider.start())
        {
            ErrorLog("failed to start autoware_auto_planning_msgs::msg::TrajectoryProvider");
            return false;
        }
        // Start the service(autoware_auto_planning_msgs::msg::TrajectoryProvider)
        if (acfw::cm::Result::OK != m_backward_filtered_trajectoryProvider.start())
        {
            ErrorLog("failed to start autoware_auto_planning_msgs::msg::TrajectoryProvider");
            return false;
        }
        // Start the service(autoware_auto_planning_msgs::msg::TrajectoryProvider)
        if (acfw::cm::Result::OK != m_merged_filtered_trajectoryProvider.start())
        {
            ErrorLog("failed to start autoware_auto_planning_msgs::msg::TrajectoryProvider");
            return false;
        }
        // Start the service(tier4_debug_msgs::msg::Float32StampedProvider)
        if (acfw::cm::Result::OK != m_closest_merged_velocityProvider.start())
        {
            ErrorLog("failed to start tier4_debug_msgs::msg::Float32StampedProvider");
            return false;
        }
        //Start the service(ACRT::autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommandProvider)
        if (acfw::cm::Result::OK != m_turn_signal_pubProvider.start())
        {
            ErrorLog("failed to start ACRT::autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommandProvider");
            return false;
        }
        //Start the service(ACRT::autoware_auto_vehicle_msgs::msg::HazardLightsCommandProvider)
        if (acfw::cm::Result::OK != m_hazard_signal_pubProvider.start())
        {
            ErrorLog("failed to start ACRT::autoware_auto_vehicle_msgs::msg::HazardLightsCommandProvider");
            return false;
        }
        //Start the service(ACRT::tier4_debug_msgs::msg::Float32StampedProvider)
        if (acfw::cm::Result::OK != m_laterr_pubProvider.start())
        {
            ErrorLog("failed to start ACRT::tier4_debug_msgs::msg::Float32StampedProvider");
            return false;
        }

        return true;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onTrajectoryState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initTrajectory()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("trajectory",
                                                          module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_trajectoryProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_trajectoryProvider.enableStateInSchedule();
            m_trajectoryProvider.enablePolicy(comm::DispatchPolicy::Default);
            m_trajectoryProvider.setPriority(comm::Priority::Medium);
            m_trajectoryProvider.setWeight(1);
            m_trajectoryProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onTrajectoryState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onOverStopVelocityState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider tier4_planning_msgs::msg::StopSpeedExceeded is called with state = %d.", static_cast<int>(state));
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initOverStopVelocity()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("over_stop_velocity",
                                                          module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_over_stop_velocityProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_over_stop_velocityProvider.enableStateInSchedule();
            m_over_stop_velocityProvider.enablePolicy(comm::DispatchPolicy::Default);
            m_over_stop_velocityProvider.setPriority(comm::Priority::Medium);
            m_over_stop_velocityProvider.setWeight(1);
            m_over_stop_velocityProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onOverStopVelocityState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onCurrentOdometryState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventConsumer nav_msgs::msg::Odometry is called with state = %d.", static_cast<int>(state));

        if (acfw::cm::Service::State::STOPPED == state)
        {
            WarnLog("re-start nav_msgs::msg::Odometry consumer due service stopped");
            m_current_odometryConsumer.start();
        }
    }

    // It will be called when the message of the service is received
    void Motion_velocity_smootherBase::onCurrentOdometryEvent(const core::ContextInfo &, const ACRT::nav_msgs::msg::Odometry *)
    {
        // Sub Class Motion_velocity_smoother should override it by need
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initCurrentOdometry()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("current_odometry",
                                                          module::ConfigurationModule::ServiceRole::Client);
        InfoLog("consumer spec is %s.", spec);
        auto res = m_current_odometryConsumer.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_current_odometryConsumer.enableStateInSchedule();
            m_current_odometryConsumer.enablePolicy(comm::DispatchPolicy::Default);
            m_current_odometryConsumer.setPriority(comm::Priority::Medium);
            m_current_odometryConsumer.setWeight(1);
            m_current_odometryConsumer.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onCurrentOdometryState, *this));
            m_current_odometryConsumer.registerHandler<ACRT::nav_msgs::msg::Odometry>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onCurrentOdometryEvent, *this));
        }
        else
        {
            ErrorLog("Fails to create event consumer service.");
        }

        return res == acfw::cm::Result::OK;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onCurrentTrajectoryState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventConsumer autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));

        if (acfw::cm::Service::State::STOPPED == state)
        {
            WarnLog("re-start autoware_auto_planning_msgs::msg::Trajectory consumer due service stopped");
            m_current_trajectoryConsumer.start();
        }
    }

    // It will be called when the message of the service is received
    void Motion_velocity_smootherBase::onCurrentTrajectoryEvent(const core::ContextInfo &, const ACRT::autoware_auto_planning_msgs::msg::Trajectory *)
    {
        // Sub Class Motion_velocity_smoother should override it by need
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initCurrentTrajectory()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("current_trajectory",
                                                          module::ConfigurationModule::ServiceRole::Client);
        InfoLog("consumer spec is %s.", spec);
        auto res = m_current_trajectoryConsumer.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_current_trajectoryConsumer.enableStateInSchedule();
            m_current_trajectoryConsumer.enablePolicy(comm::DispatchPolicy::Default);
            m_current_trajectoryConsumer.setPriority(comm::Priority::Medium);
            m_current_trajectoryConsumer.setWeight(1);
            m_current_trajectoryConsumer.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onCurrentTrajectoryState, *this));
            m_current_trajectoryConsumer.registerHandler<ACRT::autoware_auto_planning_msgs::msg::Trajectory>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onCurrentTrajectoryEvent, *this));
        }
        else
        {
            ErrorLog("Fails to create event consumer service.");
        }

        return res == acfw::cm::Result::OK;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onExternalVelocityLimitState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventConsumer tier4_planning_msgs::msg::VelocityLimit is called with state = %d.", static_cast<int>(state));

        if (acfw::cm::Service::State::STOPPED == state)
        {
            WarnLog("re-start tier4_planning_msgs::msg::VelocityLimit consumer due service stopped");
            m_external_velocity_limitConsumer.start();
        }
    }

    // It will be called when the message of the service is received
    void Motion_velocity_smootherBase::onExternalVelocityLimitEvent(const core::ContextInfo &, const ACRT::tier4_planning_msgs::msg::VelocityLimit *)
    {
        // Sub Class Motion_velocity_smoother should override it by need
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initExternalVelocityLimit()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("external_velocity_limit",
                                                          module::ConfigurationModule::ServiceRole::Client);
        InfoLog("consumer spec is %s.", spec);
        auto res = m_external_velocity_limitConsumer.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_external_velocity_limitConsumer.enableStateInSchedule();
            m_external_velocity_limitConsumer.enablePolicy(comm::DispatchPolicy::Default);
            m_external_velocity_limitConsumer.setPriority(comm::Priority::Medium);
            m_external_velocity_limitConsumer.setWeight(1);
            m_external_velocity_limitConsumer.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onExternalVelocityLimitState, *this));
            m_external_velocity_limitConsumer.registerHandler<ACRT::tier4_planning_msgs::msg::VelocityLimit>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onExternalVelocityLimitEvent, *this));
        }
        else
        {
            ErrorLog("Fails to create event consumer service.");
        }

        return res == acfw::cm::Result::OK;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onDistToStoplineState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider tier4_debug_msgs::msg::Float32Stamped is called with state = %d.", static_cast<int>(state));
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initDistToStopline()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("dist_to_stopline",
                                                          module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_dist_to_stoplineProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_dist_to_stoplineProvider.enableStateInSchedule();
            m_dist_to_stoplineProvider.enablePolicy(comm::DispatchPolicy::Default);
            m_dist_to_stoplineProvider.setPriority(comm::Priority::Medium);
            m_dist_to_stoplineProvider.setWeight(1);
            m_dist_to_stoplineProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onDistToStoplineState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onTrajectoryRawState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initTrajectoryRaw()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("trajectory_raw",
                                                          module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_trajectory_rawProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_trajectory_rawProvider.enableStateInSchedule();
            m_trajectory_rawProvider.enablePolicy(comm::DispatchPolicy::Default);
            m_trajectory_rawProvider.setPriority(comm::Priority::Medium);
            m_trajectory_rawProvider.setWeight(1);
            m_trajectory_rawProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onTrajectoryRawState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onVelocityLimitState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider tier4_planning_msgs::msg::VelocityLimit is called with state = %d.", static_cast<int>(state));
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initVelocityLimit()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("velocity_limit",
                                                          module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_velocity_limitProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_velocity_limitProvider.enableStateInSchedule();
            m_velocity_limitProvider.enablePolicy(comm::DispatchPolicy::Default);
            m_velocity_limitProvider.setPriority(comm::Priority::Medium);
            m_velocity_limitProvider.setWeight(1);
            m_velocity_limitProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onVelocityLimitState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onTrajectoryVelLimState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initTrajectoryVelLim()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("trajectory_vel_lim",
                                                          module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_trajectory_vel_limProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_trajectory_vel_limProvider.enableStateInSchedule();
            m_trajectory_vel_limProvider.enablePolicy(comm::DispatchPolicy::Default);
            m_trajectory_vel_limProvider.setPriority(comm::Priority::Medium);
            m_trajectory_vel_limProvider.setWeight(1);
            m_trajectory_vel_limProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onTrajectoryVelLimState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onTrajectoryLataccFilteredState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initTrajectoryLataccFiltered()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("trajectory_latacc_filtered",
                                                          module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_trajectory_latacc_filteredProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_trajectory_latacc_filteredProvider.enableStateInSchedule();
            m_trajectory_latacc_filteredProvider.enablePolicy(comm::DispatchPolicy::Default);
            m_trajectory_latacc_filteredProvider.setPriority(comm::Priority::Medium);
            m_trajectory_latacc_filteredProvider.setWeight(1);
            m_trajectory_latacc_filteredProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onTrajectoryLataccFilteredState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onTrajectorySteeringRateLimitedState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initTrajectorySteeringRateLimited()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("trajectory_steering_rate_limited",
                                                          module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_trajectory_steering_rate_limitedProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_trajectory_steering_rate_limitedProvider.enableStateInSchedule();
            m_trajectory_steering_rate_limitedProvider.enablePolicy(comm::DispatchPolicy::Default);
            m_trajectory_steering_rate_limitedProvider.setPriority(comm::Priority::Medium);
            m_trajectory_steering_rate_limitedProvider.setWeight(1);
            m_trajectory_steering_rate_limitedProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onTrajectorySteeringRateLimitedState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onTrajectoryResampledState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initTrajectoryResampled()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("trajectory_resampled",
                                                          module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_trajectory_resampledProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_trajectory_resampledProvider.enableStateInSchedule();
            m_trajectory_resampledProvider.enablePolicy(comm::DispatchPolicy::Default);
            m_trajectory_resampledProvider.setPriority(comm::Priority::Medium);
            m_trajectory_resampledProvider.setWeight(1);
            m_trajectory_resampledProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onTrajectoryResampledState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onDebugClosestVelocityState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider tier4_debug_msgs::msg::Float32Stamped is called with state = %d.", static_cast<int>(state));
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initDebugClosestVelocity()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("debug_closest_velocity",
                                                          module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_debug_closest_velocityProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_debug_closest_velocityProvider.enableStateInSchedule();
            m_debug_closest_velocityProvider.enablePolicy(comm::DispatchPolicy::Default);
            m_debug_closest_velocityProvider.setPriority(comm::Priority::Medium);
            m_debug_closest_velocityProvider.setWeight(1);
            m_debug_closest_velocityProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onDebugClosestVelocityState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onDebugClosestAccState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider tier4_debug_msgs::msg::Float32Stamped is called with state = %d.", static_cast<int>(state));
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initDebugClosestAcc()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("debug_closest_acc",
                                                          module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_debug_closest_accProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_debug_closest_accProvider.enableStateInSchedule();
            m_debug_closest_accProvider.enablePolicy(comm::DispatchPolicy::Default);
            m_debug_closest_accProvider.setPriority(comm::Priority::Medium);
            m_debug_closest_accProvider.setWeight(1);
            m_debug_closest_accProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onDebugClosestAccState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onDebugClosestJerkState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider tier4_debug_msgs::msg::Float32Stamped is called with state = %d.", static_cast<int>(state));
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initDebugClosestJerk()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("debug_closest_jerk",
                                                          module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_debug_closest_jerkProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_debug_closest_jerkProvider.enableStateInSchedule();
            m_debug_closest_jerkProvider.enablePolicy(comm::DispatchPolicy::Default);
            m_debug_closest_jerkProvider.setPriority(comm::Priority::Medium);
            m_debug_closest_jerkProvider.setWeight(1);
            m_debug_closest_jerkProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onDebugClosestJerkState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onDebugCalculationTimeState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider tier4_debug_msgs::msg::Float32Stamped is called with state = %d.", static_cast<int>(state));
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initDebugCalculationTime()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("debug_calculation_time",
                                                          module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_debug_calculation_timeProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_debug_calculation_timeProvider.enableStateInSchedule();
            m_debug_calculation_timeProvider.enablePolicy(comm::DispatchPolicy::Default);
            m_debug_calculation_timeProvider.setPriority(comm::Priority::Medium);
            m_debug_calculation_timeProvider.setWeight(1);
            m_debug_calculation_timeProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onDebugCalculationTimeState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onDebugClosestMaxVelocityState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider tier4_debug_msgs::msg::Float32Stamped is called with state = %d.", static_cast<int>(state));
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initDebugClosestMaxVelocity()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("debug_closest_max_velocity",
                                                          module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_debug_closest_max_velocityProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_debug_closest_max_velocityProvider.enableStateInSchedule();
            m_debug_closest_max_velocityProvider.enablePolicy(comm::DispatchPolicy::Default);
            m_debug_closest_max_velocityProvider.setPriority(comm::Priority::Medium);
            m_debug_closest_max_velocityProvider.setWeight(1);
            m_debug_closest_max_velocityProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onDebugClosestMaxVelocityState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onForwardFilteredTrajectoryState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initForwardFilteredTrajectory()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("forward_filtered_trajectory",
                                                          module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_forward_filtered_trajectoryProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_forward_filtered_trajectoryProvider.enableStateInSchedule();
            m_forward_filtered_trajectoryProvider.enablePolicy(comm::DispatchPolicy::Default);
            m_forward_filtered_trajectoryProvider.setPriority(comm::Priority::Medium);
            m_forward_filtered_trajectoryProvider.setWeight(1);
            m_forward_filtered_trajectoryProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onForwardFilteredTrajectoryState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onBackwardFilteredTrajectoryState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initBackwardFilteredTrajectory()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("backward_filtered_trajectory",
                                                          module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_backward_filtered_trajectoryProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_backward_filtered_trajectoryProvider.enableStateInSchedule();
            m_backward_filtered_trajectoryProvider.enablePolicy(comm::DispatchPolicy::Default);
            m_backward_filtered_trajectoryProvider.setPriority(comm::Priority::Medium);
            m_backward_filtered_trajectoryProvider.setWeight(1);
            m_backward_filtered_trajectoryProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onBackwardFilteredTrajectoryState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onMergedFilteredTrajectoryState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initMergedFilteredTrajectory()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("merged_filtered_trajectory",
                                                          module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_merged_filtered_trajectoryProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_merged_filtered_trajectoryProvider.enableStateInSchedule();
            m_merged_filtered_trajectoryProvider.enablePolicy(comm::DispatchPolicy::Default);
            m_merged_filtered_trajectoryProvider.setPriority(comm::Priority::Medium);
            m_merged_filtered_trajectoryProvider.setWeight(1);
            m_merged_filtered_trajectoryProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onMergedFilteredTrajectoryState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }

    // It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onClosestMergedVelocityState(const core::ContextInfo &, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider tier4_debug_msgs::msg::Float32Stamped is called with state = %d.", static_cast<int>(state));
    }

    // It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initClosestMergedVelocity()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec = configModule->getServiceSpecification("closest_merged_velocity",
                                                          module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_closest_merged_velocityProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_closest_merged_velocityProvider.enableStateInSchedule();
            m_closest_merged_velocityProvider.enablePolicy(comm::DispatchPolicy::Default);
            m_closest_merged_velocityProvider.setPriority(comm::Priority::Medium);
            m_closest_merged_velocityProvider.setWeight(1);
            m_closest_merged_velocityProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onClosestMergedVelocityState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }
    //It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onTurnSignalPubState(const core::ContextInfo&, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider ACRT::autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommand is called with state = %d.", static_cast<int>(state));
    }
    //It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initTurnSignalPub()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec
            = configModule->getServiceSpecification("turn_signal_pub",
                module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_turn_signal_pubProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_turn_signal_pubProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onTurnSignalPubState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }


    //It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onHazardSignalPubState(const core::ContextInfo&, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider ACRT::autoware_auto_vehicle_msgs::msg::HazardLightsCommand is called with state = %d.", static_cast<int>(state));
    }


    //It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initHazardSignalPub()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec
            = configModule->getServiceSpecification("hazard_signal_pub",
                module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_hazard_signal_pubProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_hazard_signal_pubProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onHazardSignalPubState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }


    //It will be called when the state of the service is changed
    void Motion_velocity_smootherBase::onLaterrPubState(const core::ContextInfo&, acfw::cm::Service::State state)
    {
        InfoLog("State:EventProvider ACRT::tier4_debug_msgs::msg::Float32Stamped is called with state = %d.", static_cast<int>(state));
    }


    //It will be called when the body context is initialized
    bool Motion_velocity_smootherBase::initLaterrPub()
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec
            = configModule->getServiceSpecification("laterr_pub",
                module::ConfigurationModule::ServiceRole::Server);
        InfoLog("provider spec is %s.", spec);
        auto res = m_laterr_pubProvider.create(spec, *this);
        if (res == acfw::cm::Result::OK)
        {
            m_laterr_pubProvider.registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&Motion_velocity_smootherBase::onLaterrPubState, *this));
        }
        else
        {
            ErrorLog("Fails to create event provider service.");
        }

        return res == acfw::cm::Result::OK;
    }


}