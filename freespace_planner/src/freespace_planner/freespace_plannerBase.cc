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
#include "freespace_plannerBase.h"





namespace wch_design
{
namespace planning
{

// Service wrapper classes
Freespace_plannerBase::~Freespace_plannerBase() noexcept = default;
Freespace_plannerBase::Freespace_plannerBase(RunnableId runnableId, std::string runnableConfig)
  : Runnable(runnableId, runnableConfig)
{
}
//Initialize the runnable instance when it starts
bool Freespace_plannerBase::init() noexcept
{

    //Initialize the service(ACRT::autoware_planning_msgs::msg::LaneletRouteConsumer)
    if (!initRouteSub())
    {
        ErrorLog("failed to init ACRT::autoware_planning_msgs::msg::LaneletRouteConsumer");
        return false;
    }
    //Initialize the service(ACRT::nav_msgs::msg::OccupancyGridConsumer)
    if (!initOccupancyGridSub())
    {
        ErrorLog("failed to init ACRT::nav_msgs::msg::OccupancyGridConsumer");
        return false;
    }
    //Initialize the service(ACRT::tier4_planning_msgs::msg::ScenarioConsumer)
    if (!initScenarioSub())
    {
        ErrorLog("failed to init ACRT::tier4_planning_msgs::msg::ScenarioConsumer");
        return false;
    }
    //Initialize the service(ACRT::nav_msgs::msg::OdometryConsumer)
    if (!initOdomSub())
    {
        ErrorLog("failed to init ACRT::nav_msgs::msg::OdometryConsumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (!initTrajectoryPub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseArrayProvider)
    if (!initDebugPoseArrayPub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseArrayProvider");
        return false;
    }
    //Initialize the service(ACRT::std_msgs::msg::BoolProvider)
    if (!initParkingStatePub())
    {
        ErrorLog("failed to init ACRT::std_msgs::msg::BoolProvider");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseArrayProvider)
    if (!initDebugPartialPoseArrayPub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseArrayProvider");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (!initSubGoal1())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (!initSubGoal2())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (!initSubCuspPoint())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_vehicle_msgs::msg::ControlModeReportConsumer)
    if (!initSubControlMode())
    {
        ErrorLog("failed to init ACRT::autoware_auto_vehicle_msgs::msg::ControlModeReportConsumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_system_msgs::msg::AutowareStateConsumer)
    if (!initSubAutowareState())
    {
        ErrorLog("failed to init ACRT::autoware_auto_system_msgs::msg::AutowareStateConsumer");
        return false;
    }
    //Initialize the service(ACRT::std_msgs::msg::BoolConsumer)
    if (!initSubIsInLane())
    {
        ErrorLog("failed to init ACRT::std_msgs::msg::BoolConsumer");
        return false;
    }
    //Initialize the service(ACRT::kq_msgs::msg::GoalReachedConsumer)
    if (!initSubPlanningStatus())
    {
        ErrorLog("failed to init ACRT::kq_msgs::msg::GoalReachedConsumer");
        return false;
    }
    //Initialize the service(ACRT::std_msgs::msg::UInt8Consumer)
    if (!initSubControlData())
    {
        ErrorLog("failed to init ACRT::std_msgs::msg::UInt8Consumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer)
    if (!initSubLaneletMap())
    {
        ErrorLog("failed to init ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (!initEbTrajectoryPub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseStampedProvider)
    if (!initGoalPub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseStampedProvider");
        return false;
    }
    //Initialize the service(ACRT::std_msgs::msg::BoolProvider)
    if (!initPlanningStatePub())
    {
        ErrorLog("failed to init ACRT::std_msgs::msg::BoolProvider");
        return false;
    }
    //Initialize the service(ACRT::operation_msgs::srv::EngageCaller)
    if (!initClientEngage())
    {
        ErrorLog("failed to init ACRT::operation_msgs::srv::EngageCaller");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (!initOriginTrajectoryPub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (!initSqpTrajectoryPub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (!initNewSqpTrajectoryPub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseArrayProvider)
    if (!initDebugPartialEbPoseArrayPub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseArrayProvider");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseArrayProvider)
    if (!initDebugSqpPoseArrayPub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseArrayProvider");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseArrayProvider)
    if (!initDebugNewSqpPoseArrayPub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseArrayProvider");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseStampedProvider)
    if (!initStopPointPub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseStampedProvider");
        return false;
    }
    //Initialize the service(ACRT::std_msgs::msg::UInt8Consumer)
    if (!initSubReplanCountThresholdData())
    {
        ErrorLog("failed to init ACRT::std_msgs::msg::UInt8Consumer");
        return false;
    }

    //Start the service(ACRT::autoware_planning_msgs::msg::LaneletRouteConsumer)
    if (acfw::cm::Result::OK != m_route_sub_Consumer.start())
    {
        ErrorLog("failed to start ACRT::autoware_planning_msgs::msg::LaneletRouteConsumer");
        return false;
    }
    //Start the service(ACRT::nav_msgs::msg::OccupancyGridConsumer)
    if (acfw::cm::Result::OK != m_occupancy_grid_sub_Consumer.start())
    {
        ErrorLog("failed to start ACRT::nav_msgs::msg::OccupancyGridConsumer");
        return false;
    }
    //Start the service(ACRT::tier4_planning_msgs::msg::ScenarioConsumer)
    if (acfw::cm::Result::OK != m_scenario_sub_Consumer.start())
    {
        ErrorLog("failed to start ACRT::tier4_planning_msgs::msg::ScenarioConsumer");
        return false;
    }
    //Start the service(ACRT::nav_msgs::msg::OdometryConsumer)
    if (acfw::cm::Result::OK != m_odom_sub_Consumer.start())
    {
        ErrorLog("failed to start ACRT::nav_msgs::msg::OdometryConsumer");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_trajectory_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseArrayProvider)
    if (acfw::cm::Result::OK != m_debug_pose_array_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseArrayProvider");
        return false;
    }
    //Start the service(ACRT::std_msgs::msg::BoolProvider)
    if (acfw::cm::Result::OK != m_parking_state_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::std_msgs::msg::BoolProvider");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseArrayProvider)
    if (acfw::cm::Result::OK != m_debug_partial_pose_array_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseArrayProvider");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (acfw::cm::Result::OK != m_sub_goal1_Consumer.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (acfw::cm::Result::OK != m_sub_goal2_Consumer.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (acfw::cm::Result::OK != m_sub_cusp_point_Consumer.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Start the service(ACRT::autoware_auto_vehicle_msgs::msg::ControlModeReportConsumer)
    if (acfw::cm::Result::OK != m_sub_control_mode_Consumer.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_vehicle_msgs::msg::ControlModeReportConsumer");
        return false;
    }
    //Start the service(ACRT::autoware_auto_system_msgs::msg::AutowareStateConsumer)
    if (acfw::cm::Result::OK != m_sub_autoware_state_Consumer.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_system_msgs::msg::AutowareStateConsumer");
        return false;
    }
    //Start the service(ACRT::std_msgs::msg::BoolConsumer)
    if (acfw::cm::Result::OK != m_sub_is_in_lane_Consumer.start())
    {
        ErrorLog("failed to start ACRT::std_msgs::msg::BoolConsumer");
        return false;
    }
    //Start the service(ACRT::kq_msgs::msg::GoalReachedConsumer)
    if (acfw::cm::Result::OK != m_sub_planning_status_Consumer.start())
    {
        ErrorLog("failed to start ACRT::kq_msgs::msg::GoalReachedConsumer");
        return false;
    }
    //Start the service(ACRT::std_msgs::msg::UInt8Consumer)
    if (acfw::cm::Result::OK != m_sub_control_data_Consumer.start())
    {
        ErrorLog("failed to start ACRT::std_msgs::msg::UInt8Consumer");
        return false;
    }
    //Start the service(ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer)
    if (acfw::cm::Result::OK != m_sub_lanelet_map_Consumer.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_eb_trajectory_pubProvider.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseStampedProvider)
    if (acfw::cm::Result::OK != m_goal_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseStampedProvider");
        return false;
    }
    //Start the service(ACRT::std_msgs::msg::BoolProvider)
    if (acfw::cm::Result::OK != m_planning_state_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::std_msgs::msg::BoolProvider");
        return false;
    }
    //Start the service(ACRT::operation_msgs::srv::EngageCaller)
    if (acfw::cm::Result::OK != m_client_engage_Caller.start())
    {
        ErrorLog("failed to start ACRT::operation_msgs::srv::EngageCaller");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_origin_trajectory_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_sqp_trajectory_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_new_sqp_trajectory_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseArrayProvider)
    if (acfw::cm::Result::OK != m_debug_partial_eb_pose_array_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseArrayProvider");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseArrayProvider)
    if (acfw::cm::Result::OK != m_debug_sqp_pose_array_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseArrayProvider");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseArrayProvider)
    if (acfw::cm::Result::OK != m_debug_new_sqp_pose_array_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseArrayProvider");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseStampedProvider)
    if (acfw::cm::Result::OK != m_stop_point_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseStampedProvider");
        return false;
    }
    //Start the service(ACRT::std_msgs::msg::UInt8Consumer)
    if (acfw::cm::Result::OK != m_sub_replan_count_threshold_data_Consumer.start())
    {
        ErrorLog("failed to start ACRT::std_msgs::msg::UInt8Consumer");
        return false;
    }

    return true;
}

//It will be called when the state of the service is changed
void Freespace_plannerBase::onRouteSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_planning_msgs::msg::LaneletRoute is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_planning_msgs::msg::LaneletRoute consumer due service stopped");
        m_route_sub_Consumer.start();
    }
}


//It will be called when the message of the service is received
void Freespace_plannerBase::onRouteSubEvent(const core::ContextInfo&, const ACRT::autoware_planning_msgs::msg::LaneletRoute*)
{
    // Sub Class Freespace_planner should override it by need
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initRouteSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("route_sub_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_route_sub_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_route_sub_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onRouteSubState, *this));
        m_route_sub_Consumer.registerHandler<ACRT::autoware_planning_msgs::msg::LaneletRoute>(
            utils::FunctionBuilder(&Freespace_plannerBase::onRouteSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onOccupancyGridSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::nav_msgs::msg::OccupancyGrid is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::nav_msgs::msg::OccupancyGrid consumer due service stopped");
        m_occupancy_grid_sub_Consumer.start();
    }
}


//It will be called when the message of the service is received
void Freespace_plannerBase::onOccupancyGridSubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::OccupancyGrid*)
{
    // Sub Class Freespace_planner should override it by need
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initOccupancyGridSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("occupancy_grid_sub_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_occupancy_grid_sub_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_occupancy_grid_sub_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onOccupancyGridSubState, *this));
        m_occupancy_grid_sub_Consumer.registerHandler<ACRT::nav_msgs::msg::OccupancyGrid>(
            utils::FunctionBuilder(&Freespace_plannerBase::onOccupancyGridSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onScenarioSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::tier4_planning_msgs::msg::Scenario is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::tier4_planning_msgs::msg::Scenario consumer due service stopped");
        m_scenario_sub_Consumer.start();
    }
}


//It will be called when the message of the service is received
void Freespace_plannerBase::onScenarioSubEvent(const core::ContextInfo&, const ACRT::tier4_planning_msgs::msg::Scenario*)
{
    // Sub Class Freespace_planner should override it by need
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initScenarioSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("scenario_sub_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_scenario_sub_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_scenario_sub_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onScenarioSubState, *this));
        m_scenario_sub_Consumer.registerHandler<ACRT::tier4_planning_msgs::msg::Scenario>(
            utils::FunctionBuilder(&Freespace_plannerBase::onScenarioSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onOdomSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::nav_msgs::msg::Odometry is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::nav_msgs::msg::Odometry consumer due service stopped");
        m_odom_sub_Consumer.start();
    }
}


//It will be called when the message of the service is received
void Freespace_plannerBase::onOdomSubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry*)
{
    // Sub Class Freespace_planner should override it by need
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initOdomSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("odom_sub_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_odom_sub_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_odom_sub_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onOdomSubState, *this));
        m_odom_sub_Consumer.registerHandler<ACRT::nav_msgs::msg::Odometry>(
            utils::FunctionBuilder(&Freespace_plannerBase::onOdomSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onTrajectoryPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initTrajectoryPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("trajectory_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_trajectory_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_trajectory_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onTrajectoryPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onDebugPoseArrayPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::geometry_msgs::msg::PoseArray is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initDebugPoseArrayPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_pose_array_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_pose_array_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_pose_array_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onDebugPoseArrayPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onParkingStatePubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::std_msgs::msg::Bool is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initParkingStatePub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("parking_state_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_parking_state_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_parking_state_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onParkingStatePubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onDebugPartialPoseArrayPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::geometry_msgs::msg::PoseArray is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initDebugPartialPoseArrayPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_partial_pose_array_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_partial_pose_array_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_partial_pose_array_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onDebugPartialPoseArrayPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onSubGoal1State(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::geometry_msgs::msg::PoseStamped consumer due service stopped");
        m_sub_goal1_Consumer.start();
    }
}


//It will be called when the message of the service is received
void Freespace_plannerBase::onSubGoal1Event(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped*)
{
    // Sub Class Freespace_planner should override it by need
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initSubGoal1()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_goal1_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_goal1_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_goal1_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSubGoal1State, *this));
        m_sub_goal1_Consumer.registerHandler<ACRT::geometry_msgs::msg::PoseStamped>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSubGoal1Event, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onSubGoal2State(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::geometry_msgs::msg::PoseStamped consumer due service stopped");
        m_sub_goal2_Consumer.start();
    }
}


//It will be called when the message of the service is received
void Freespace_plannerBase::onSubGoal2Event(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped*)
{
    // Sub Class Freespace_planner should override it by need
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initSubGoal2()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_goal2_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_goal2_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_goal2_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSubGoal2State, *this));
        m_sub_goal2_Consumer.registerHandler<ACRT::geometry_msgs::msg::PoseStamped>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSubGoal2Event, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onSubCuspPointState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::geometry_msgs::msg::PoseStamped consumer due service stopped");
        m_sub_cusp_point_Consumer.start();
    }
}


//It will be called when the message of the service is received
void Freespace_plannerBase::onSubCuspPointEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped*)
{
    // Sub Class Freespace_planner should override it by need
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initSubCuspPoint()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_cusp_point_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_cusp_point_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_cusp_point_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSubCuspPointState, *this));
        m_sub_cusp_point_Consumer.registerHandler<ACRT::geometry_msgs::msg::PoseStamped>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSubCuspPointEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onSubControlModeState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_vehicle_msgs::msg::ControlModeReport is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_vehicle_msgs::msg::ControlModeReport consumer due service stopped");
        m_sub_control_mode_Consumer.start();
    }
}


//It will be called when the message of the service is received
void Freespace_plannerBase::onSubControlModeEvent(const core::ContextInfo&, const ACRT::autoware_auto_vehicle_msgs::msg::ControlModeReport*)
{
    // Sub Class Freespace_planner should override it by need
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initSubControlMode()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_control_mode_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_control_mode_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_control_mode_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSubControlModeState, *this));
        m_sub_control_mode_Consumer.registerHandler<ACRT::autoware_auto_vehicle_msgs::msg::ControlModeReport>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSubControlModeEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onSubAutowareStateState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_system_msgs::msg::AutowareState is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_system_msgs::msg::AutowareState consumer due service stopped");
        m_sub_autoware_state_Consumer.start();
    }
}


//It will be called when the message of the service is received
void Freespace_plannerBase::onSubAutowareStateEvent(const core::ContextInfo&, const ACRT::autoware_auto_system_msgs::msg::AutowareState*)
{
    // Sub Class Freespace_planner should override it by need
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initSubAutowareState()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_autoware_state_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_autoware_state_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_autoware_state_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSubAutowareStateState, *this));
        m_sub_autoware_state_Consumer.registerHandler<ACRT::autoware_auto_system_msgs::msg::AutowareState>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSubAutowareStateEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onSubIsInLaneState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::std_msgs::msg::Bool is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::std_msgs::msg::Bool consumer due service stopped");
        m_sub_is_in_lane_Consumer.start();
    }
}


//It will be called when the message of the service is received
void Freespace_plannerBase::onSubIsInLaneEvent(const core::ContextInfo&, const ACRT::std_msgs::msg::Bool*)
{
    // Sub Class Freespace_planner should override it by need
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initSubIsInLane()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_is_in_lane_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_is_in_lane_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_is_in_lane_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSubIsInLaneState, *this));
        m_sub_is_in_lane_Consumer.registerHandler<ACRT::std_msgs::msg::Bool>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSubIsInLaneEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onSubPlanningStatusState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::kq_msgs::msg::GoalReached is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::kq_msgs::msg::GoalReached consumer due service stopped");
        m_sub_planning_status_Consumer.start();
    }
}


//It will be called when the message of the service is received
void Freespace_plannerBase::onSubPlanningStatusEvent(const core::ContextInfo&, const ACRT::kq_msgs::msg::GoalReached*)
{
    // Sub Class Freespace_planner should override it by need
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initSubPlanningStatus()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_planning_status_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_planning_status_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_planning_status_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSubPlanningStatusState, *this));
        m_sub_planning_status_Consumer.registerHandler<ACRT::kq_msgs::msg::GoalReached>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSubPlanningStatusEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onSubControlDataState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::std_msgs::msg::UInt8 is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::std_msgs::msg::UInt8 consumer due service stopped");
        m_sub_control_data_Consumer.start();
    }
}


//It will be called when the message of the service is received
void Freespace_plannerBase::onSubControlDataEvent(const core::ContextInfo&, const ACRT::std_msgs::msg::UInt8*)
{
    // Sub Class Freespace_planner should override it by need
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initSubControlData()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_control_data_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_control_data_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_control_data_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSubControlDataState, *this));
        m_sub_control_data_Consumer.registerHandler<ACRT::std_msgs::msg::UInt8>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSubControlDataEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onSubLaneletMapState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_mapping_msgs::msg::HADMapBin is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_mapping_msgs::msg::HADMapBin consumer due service stopped");
        m_sub_lanelet_map_Consumer.start();
    }
}


//It will be called when the message of the service is received
void Freespace_plannerBase::onSubLaneletMapEvent(const core::ContextInfo&, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin*)
{
    // Sub Class Freespace_planner should override it by need
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initSubLaneletMap()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_lanelet_map_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_lanelet_map_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_lanelet_map_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSubLaneletMapState, *this));
        m_sub_lanelet_map_Consumer.registerHandler<ACRT::autoware_auto_mapping_msgs::msg::HADMapBin>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSubLaneletMapEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onEbTrajectoryPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initEbTrajectoryPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("eb_trajectory_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_eb_trajectory_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_eb_trajectory_pubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onEbTrajectoryPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onGoalPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initGoalPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("goal_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_goal_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_goal_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onGoalPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onPlanningStatePubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::std_msgs::msg::Bool is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initPlanningStatePub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("planning_state_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_planning_state_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_planning_state_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onPlanningStatePubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service(ACRT::operation_msgs::srv::EngageCaller) is changed
void Freespace_plannerBase::onClientEngageState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:MethodCaller ACRT::operation_msgs::srv::Engage is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::operation_msgs::srv::Engage caller due service stopped");
        m_client_engage_Caller.start();
    }
}


//It will be called when the calling method(ACRT::operation_msgs::srv::EngageCaller) returns
void Freespace_plannerBase::onCallMethodClientEngageReply(const core::ContextInfo&, acfw::cm::Result result, const ACRT::operation_msgs::srv::EngageReturn* reply)
{
    // Sub Class Freespace_planner should override it by need
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initClientEngage()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("client_engage_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("caller spec is %s.", spec);
    auto res = m_client_engage_Caller.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_client_engage_Caller.registerHandler<acfw::cm::Service::State>(utils::FunctionBuilder(&Freespace_plannerBase::onClientEngageState, *this));
    }
    else
    {
        ErrorLog("Fails to create method caller service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onOriginTrajectoryPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initOriginTrajectoryPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("origin_trajectory_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_origin_trajectory_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_origin_trajectory_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onOriginTrajectoryPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onSqpTrajectoryPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initSqpTrajectoryPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sqp_trajectory_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_sqp_trajectory_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sqp_trajectory_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSqpTrajectoryPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onNewSqpTrajectoryPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initNewSqpTrajectoryPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("new_sqp_trajectory_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_new_sqp_trajectory_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_new_sqp_trajectory_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onNewSqpTrajectoryPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onDebugPartialEbPoseArrayPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::geometry_msgs::msg::PoseArray is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initDebugPartialEbPoseArrayPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_partial_eb_pose_array_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_partial_eb_pose_array_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_partial_eb_pose_array_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onDebugPartialEbPoseArrayPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onDebugSqpPoseArrayPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::geometry_msgs::msg::PoseArray is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initDebugSqpPoseArrayPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_sqp_pose_array_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_sqp_pose_array_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_sqp_pose_array_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onDebugSqpPoseArrayPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onDebugNewSqpPoseArrayPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::geometry_msgs::msg::PoseArray is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initDebugNewSqpPoseArrayPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_new_sqp_pose_array_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_new_sqp_pose_array_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_new_sqp_pose_array_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onDebugNewSqpPoseArrayPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Freespace_plannerBase::onStopPointPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initStopPointPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("stop_point_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_stop_point_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_stop_point_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onStopPointPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}

//It will be called when the state of the service is changed
void Freespace_plannerBase::onSubReplanCountThresholdDataState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::std_msgs::msg::UInt8 is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::std_msgs::msg::UInt8 consumer due service stopped");
        m_sub_replan_count_threshold_data_Consumer.start();
    }
}


//It will be called when the message of the service is received
void Freespace_plannerBase::onSubReplanCountThresholdDataEvent(const core::ContextInfo&, const ACRT::std_msgs::msg::UInt8*)
{
    // Sub Class Freespace_planner should override it by need
}


//It will be called when the body context is initialized
bool Freespace_plannerBase::initSubReplanCountThresholdData()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_replan_count_threshold_data_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_replan_count_threshold_data_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_replan_count_threshold_data_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSubReplanCountThresholdDataState, *this));
        m_sub_replan_count_threshold_data_Consumer.registerHandler<ACRT::std_msgs::msg::UInt8>(
            utils::FunctionBuilder(&Freespace_plannerBase::onSubReplanCountThresholdDataEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


}
}