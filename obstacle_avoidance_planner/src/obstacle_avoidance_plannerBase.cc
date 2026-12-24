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
#include "obstacle_avoidance_plannerBase.h"


namespace wch_design
{
namespace planning
{

//Initialize the runnable instance when it starts
bool Obstacle_avoidance_plannerBase::init() noexcept
{

    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (!initTrajPub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (!initDebugEbTrajPub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (!initDebugExtendedFixedTrajPub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (!initDebugExtendedNonFixedTrajPub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (!initDebugMptFixedTrajPub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (!initDebugMptRefTrajPub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (!initDebugMptTrajPub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Initialize the service(ACRT::visualization_msgs::msg::MarkerArrayProvider)
    if (!initDebugMarkersPub())
    {
        ErrorLog("failed to init ACRT::visualization_msgs::msg::MarkerArrayProvider");
        return false;
    }
    //Initialize the service(ACRT::visualization_msgs::msg::MarkerArrayProvider)
    if (!initDebugWallMarkersPub())
    {
        ErrorLog("failed to init ACRT::visualization_msgs::msg::MarkerArrayProvider");
        return false;
    }
    //Initialize the service(ACRT::nav_msgs::msg::OccupancyGridProvider)
    if (!initDebugClearanceMapPub())
    {
        ErrorLog("failed to init ACRT::nav_msgs::msg::OccupancyGridProvider");
        return false;
    }
    //Initialize the service(ACRT::nav_msgs::msg::OccupancyGridProvider)
    if (!initDebugObjectClearanceMapPub())
    {
        ErrorLog("failed to init ACRT::nav_msgs::msg::OccupancyGridProvider");
        return false;
    }
    //Initialize the service(ACRT::nav_msgs::msg::OccupancyGridProvider)
    if (!initDebugAreaWithObjectsPub())
    {
        ErrorLog("failed to init ACRT::nav_msgs::msg::OccupancyGridProvider");
        return false;
    }
    //Initialize the service(ACRT::tier4_debug_msgs::msg::StringStampedProvider)
    if (!initDebugMsgPub())
    {
        ErrorLog("failed to init ACRT::tier4_debug_msgs::msg::StringStampedProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::PathConsumer)
    if (!initPathSub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::PathConsumer");
        return false;
    }
    //Initialize the service(ACRT::nav_msgs::msg::OdometryConsumer)
    if (!initOdomSub())
    {
        ErrorLog("failed to init ACRT::nav_msgs::msg::OdometryConsumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer)
    if (!initObjectsSub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer");
        return false;
    }
    //Initialize the service(ACRT::tier4_planning_msgs::msg::EnableAvoidanceConsumer)
    if (!initIsAvoidanceSub())
    {
        ErrorLog("failed to init ACRT::tier4_planning_msgs::msg::EnableAvoidanceConsumer");
        return false;
    }

    //Start the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_traj_pubProvider.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_debug_eb_traj_pubProvider.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_debug_extended_fixed_traj_pubProvider.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_debug_extended_non_fixed_traj_pubProvider.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_debug_mpt_fixed_traj_pubProvider.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_debug_mpt_ref_traj_pubProvider.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_debug_mpt_traj_pubProvider.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Start the service(ACRT::visualization_msgs::msg::MarkerArrayProvider)
    if (acfw::cm::Result::OK != m_debug_markers_pubProvider.start())
    {
        ErrorLog("failed to start ACRT::visualization_msgs::msg::MarkerArrayProvider");
        return false;
    }
    //Start the service(ACRT::visualization_msgs::msg::MarkerArrayProvider)
    if (acfw::cm::Result::OK != m_debug_wall_markers_pubProvider.start())
    {
        ErrorLog("failed to start ACRT::visualization_msgs::msg::MarkerArrayProvider");
        return false;
    }
    //Start the service(ACRT::nav_msgs::msg::OccupancyGridProvider)
    if (acfw::cm::Result::OK != m_debug_clearance_map_pubProvider.start())
    {
        ErrorLog("failed to start ACRT::nav_msgs::msg::OccupancyGridProvider");
        return false;
    }
    //Start the service(ACRT::nav_msgs::msg::OccupancyGridProvider)
    if (acfw::cm::Result::OK != m_debug_object_clearance_map_pubProvider.start())
    {
        ErrorLog("failed to start ACRT::nav_msgs::msg::OccupancyGridProvider");
        return false;
    }
    //Start the service(ACRT::nav_msgs::msg::OccupancyGridProvider)
    if (acfw::cm::Result::OK != m_debug_area_with_objects_pubProvider.start())
    {
        ErrorLog("failed to start ACRT::nav_msgs::msg::OccupancyGridProvider");
        return false;
    }
    //Start the service(ACRT::tier4_debug_msgs::msg::StringStampedProvider)
    if (acfw::cm::Result::OK != m_debug_msg_pubProvider.start())
    {
        ErrorLog("failed to start ACRT::tier4_debug_msgs::msg::StringStampedProvider");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::PathConsumer)
    if (acfw::cm::Result::OK != m_path_subConsumer.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::PathConsumer");
        return false;
    }
    //Start the service(ACRT::nav_msgs::msg::OdometryConsumer)
    if (acfw::cm::Result::OK != m_odom_subConsumer.start())
    {
        ErrorLog("failed to start ACRT::nav_msgs::msg::OdometryConsumer");
        return false;
    }
    //Start the service(ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer)
    if (acfw::cm::Result::OK != m_objects_subConsumer.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer");
        return false;
    }
    //Start the service(ACRT::tier4_planning_msgs::msg::EnableAvoidanceConsumer)
    if (acfw::cm::Result::OK != m_is_avoidance_subConsumer.start())
    {
        ErrorLog("failed to start ACRT::tier4_planning_msgs::msg::EnableAvoidanceConsumer");
        return false;
    }

    return true;
}

//It will be called when the state of the service is changed
void Obstacle_avoidance_plannerBase::onTrajPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_plannerBase::initTrajPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("traj_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_traj_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_traj_pubProvider.enableStateInSchedule();
        m_traj_pubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_traj_pubProvider.setPriority(comm::Priority::Medium);
        m_traj_pubProvider.setWeight(1);
        m_traj_pubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onTrajPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_plannerBase::onDebugEbTrajPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_plannerBase::initDebugEbTrajPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_eb_traj_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_eb_traj_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_eb_traj_pubProvider.enableStateInSchedule();
        m_debug_eb_traj_pubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_debug_eb_traj_pubProvider.setPriority(comm::Priority::Medium);
        m_debug_eb_traj_pubProvider.setWeight(1);
        m_debug_eb_traj_pubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onDebugEbTrajPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_plannerBase::onDebugExtendedFixedTrajPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_plannerBase::initDebugExtendedFixedTrajPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_extended_fixed_traj_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_extended_fixed_traj_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_extended_fixed_traj_pubProvider.enableStateInSchedule();
        m_debug_extended_fixed_traj_pubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_debug_extended_fixed_traj_pubProvider.setPriority(comm::Priority::Medium);
        m_debug_extended_fixed_traj_pubProvider.setWeight(1);
        m_debug_extended_fixed_traj_pubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onDebugExtendedFixedTrajPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_plannerBase::onDebugExtendedNonFixedTrajPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_plannerBase::initDebugExtendedNonFixedTrajPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_extended_non_fixed_traj_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_extended_non_fixed_traj_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_extended_non_fixed_traj_pubProvider.enableStateInSchedule();
        m_debug_extended_non_fixed_traj_pubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_debug_extended_non_fixed_traj_pubProvider.setPriority(comm::Priority::Medium);
        m_debug_extended_non_fixed_traj_pubProvider.setWeight(1);
        m_debug_extended_non_fixed_traj_pubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onDebugExtendedNonFixedTrajPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_plannerBase::onDebugMptFixedTrajPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_plannerBase::initDebugMptFixedTrajPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_mpt_fixed_traj_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_mpt_fixed_traj_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_mpt_fixed_traj_pubProvider.enableStateInSchedule();
        m_debug_mpt_fixed_traj_pubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_debug_mpt_fixed_traj_pubProvider.setPriority(comm::Priority::Medium);
        m_debug_mpt_fixed_traj_pubProvider.setWeight(1);
        m_debug_mpt_fixed_traj_pubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onDebugMptFixedTrajPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_plannerBase::onDebugMptRefTrajPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_plannerBase::initDebugMptRefTrajPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_mpt_ref_traj_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_mpt_ref_traj_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_mpt_ref_traj_pubProvider.enableStateInSchedule();
        m_debug_mpt_ref_traj_pubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_debug_mpt_ref_traj_pubProvider.setPriority(comm::Priority::Medium);
        m_debug_mpt_ref_traj_pubProvider.setWeight(1);
        m_debug_mpt_ref_traj_pubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onDebugMptRefTrajPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_plannerBase::onDebugMptTrajPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_plannerBase::initDebugMptTrajPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_mpt_traj_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_mpt_traj_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_mpt_traj_pubProvider.enableStateInSchedule();
        m_debug_mpt_traj_pubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_debug_mpt_traj_pubProvider.setPriority(comm::Priority::Medium);
        m_debug_mpt_traj_pubProvider.setWeight(1);
        m_debug_mpt_traj_pubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onDebugMptTrajPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_plannerBase::onDebugMarkersPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::visualization_msgs::msg::MarkerArray is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_plannerBase::initDebugMarkersPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_markers_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_markers_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_markers_pubProvider.enableStateInSchedule();
        m_debug_markers_pubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_debug_markers_pubProvider.setPriority(comm::Priority::Medium);
        m_debug_markers_pubProvider.setWeight(1);
        m_debug_markers_pubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onDebugMarkersPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_plannerBase::onDebugWallMarkersPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::visualization_msgs::msg::MarkerArray is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_plannerBase::initDebugWallMarkersPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_wall_markers_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_wall_markers_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_wall_markers_pubProvider.enableStateInSchedule();
        m_debug_wall_markers_pubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_debug_wall_markers_pubProvider.setPriority(comm::Priority::Medium);
        m_debug_wall_markers_pubProvider.setWeight(1);
        m_debug_wall_markers_pubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onDebugWallMarkersPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_plannerBase::onDebugClearanceMapPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::nav_msgs::msg::OccupancyGrid is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_plannerBase::initDebugClearanceMapPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_clearance_map_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_clearance_map_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_clearance_map_pubProvider.enableStateInSchedule();
        m_debug_clearance_map_pubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_debug_clearance_map_pubProvider.setPriority(comm::Priority::Medium);
        m_debug_clearance_map_pubProvider.setWeight(1);
        m_debug_clearance_map_pubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onDebugClearanceMapPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_plannerBase::onDebugObjectClearanceMapPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::nav_msgs::msg::OccupancyGrid is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_plannerBase::initDebugObjectClearanceMapPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_object_clearance_map_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_object_clearance_map_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_object_clearance_map_pubProvider.enableStateInSchedule();
        m_debug_object_clearance_map_pubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_debug_object_clearance_map_pubProvider.setPriority(comm::Priority::Medium);
        m_debug_object_clearance_map_pubProvider.setWeight(1);
        m_debug_object_clearance_map_pubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onDebugObjectClearanceMapPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_plannerBase::onDebugAreaWithObjectsPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::nav_msgs::msg::OccupancyGrid is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_plannerBase::initDebugAreaWithObjectsPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_area_with_objects_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_area_with_objects_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_area_with_objects_pubProvider.enableStateInSchedule();
        m_debug_area_with_objects_pubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_debug_area_with_objects_pubProvider.setPriority(comm::Priority::Medium);
        m_debug_area_with_objects_pubProvider.setWeight(1);
        m_debug_area_with_objects_pubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onDebugAreaWithObjectsPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_plannerBase::onDebugMsgPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::tier4_debug_msgs::msg::StringStamped is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_plannerBase::initDebugMsgPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_msg_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_msg_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_msg_pubProvider.enableStateInSchedule();
        m_debug_msg_pubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_debug_msg_pubProvider.setPriority(comm::Priority::Medium);
        m_debug_msg_pubProvider.setWeight(1);
        m_debug_msg_pubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onDebugMsgPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_plannerBase::onPathSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_planning_msgs::msg::Path is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_planning_msgs::msg::Path consumer due service stopped");
        m_path_subConsumer.start();
    }
}


//It will be called when the message of the service is received
void Obstacle_avoidance_plannerBase::onPathSubEvent(const core::ContextInfo&, const ACRT::autoware_auto_planning_msgs::msg::Path*)
{
    // Sub Class Obstacle_avoidance_planner should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_plannerBase::initPathSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("path_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_path_subConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_path_subConsumer.enableStateInSchedule();
        m_path_subConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_path_subConsumer.setPriority(comm::Priority::Medium);
        m_path_subConsumer.setWeight(1);
        m_path_subConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onPathSubState, *this));
        m_path_subConsumer.registerHandler<ACRT::autoware_auto_planning_msgs::msg::Path>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onPathSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_plannerBase::onOdomSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::nav_msgs::msg::Odometry is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::nav_msgs::msg::Odometry consumer due service stopped");
        m_odom_subConsumer.start();
    }
}


//It will be called when the message of the service is received
void Obstacle_avoidance_plannerBase::onOdomSubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry*)
{
    // Sub Class Obstacle_avoidance_planner should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_plannerBase::initOdomSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("odom_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_odom_subConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_odom_subConsumer.enableStateInSchedule();
        m_odom_subConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_odom_subConsumer.setPriority(comm::Priority::Medium);
        m_odom_subConsumer.setWeight(1);
        m_odom_subConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onOdomSubState, *this));
        m_odom_subConsumer.registerHandler<ACRT::nav_msgs::msg::Odometry>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onOdomSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_plannerBase::onObjectsSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_perception_msgs::msg::PredictedObjects is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_perception_msgs::msg::PredictedObjects consumer due service stopped");
        m_objects_subConsumer.start();
    }
}


//It will be called when the message of the service is received
void Obstacle_avoidance_plannerBase::onObjectsSubEvent(const core::ContextInfo&, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects*)
{
    // Sub Class Obstacle_avoidance_planner should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_plannerBase::initObjectsSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("objects_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_objects_subConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_objects_subConsumer.enableStateInSchedule();
        m_objects_subConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_objects_subConsumer.setPriority(comm::Priority::Medium);
        m_objects_subConsumer.setWeight(1);
        m_objects_subConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onObjectsSubState, *this));
        m_objects_subConsumer.registerHandler<ACRT::autoware_auto_perception_msgs::msg::PredictedObjects>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onObjectsSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_plannerBase::onIsAvoidanceSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::tier4_planning_msgs::msg::EnableAvoidance is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::tier4_planning_msgs::msg::EnableAvoidance consumer due service stopped");
        m_is_avoidance_subConsumer.start();
    }
}


//It will be called when the message of the service is received
void Obstacle_avoidance_plannerBase::onIsAvoidanceSubEvent(const core::ContextInfo&, const ACRT::tier4_planning_msgs::msg::EnableAvoidance*)
{
    // Sub Class Obstacle_avoidance_planner should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_plannerBase::initIsAvoidanceSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("is_avoidance_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_is_avoidance_subConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_is_avoidance_subConsumer.enableStateInSchedule();
        m_is_avoidance_subConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_is_avoidance_subConsumer.setPriority(comm::Priority::Medium);
        m_is_avoidance_subConsumer.setWeight(1);
        m_is_avoidance_subConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onIsAvoidanceSubState, *this));
        m_is_avoidance_subConsumer.registerHandler<ACRT::tier4_planning_msgs::msg::EnableAvoidance>(
            utils::FunctionBuilder(&Obstacle_avoidance_plannerBase::onIsAvoidanceSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}




}
}