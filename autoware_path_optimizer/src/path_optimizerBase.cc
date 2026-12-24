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
#include "path_optimizerBase.h"





namespace wch_design
{
namespace planning
{

// Service wrapper classes
Path_optimizerBase::~Path_optimizerBase() noexcept = default;
Path_optimizerBase::Path_optimizerBase(RunnableId runnableId, std::string runnableConfig)
  : Runnable(runnableId, runnableConfig)
{
}
//Initialize the runnable instance when it starts
bool Path_optimizerBase::init() noexcept
{

    //Initialize the service(ACRT::autoware_planning_msgs::msg::TrajectoryProvider)
    if (!initTrajPub())
    {
        ErrorLog("failed to init ACRT::autoware_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (!initTrajGalacticPub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Initialize the service(ACRT::visualization_msgs::msg::MarkerArrayProvider)
    if (!initVirtualWallPub())
    {
        ErrorLog("failed to init ACRT::visualization_msgs::msg::MarkerArrayProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_planning_msgs::msg::TrajectoryProvider)
    if (!initDebugExtendedTrajPub())
    {
        ErrorLog("failed to init ACRT::autoware_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_internal_debug_msgs::msg::StringStampedProvider)
    if (!initDebugCalculationTimeStrPub())
    {
        ErrorLog("failed to init ACRT::autoware_internal_debug_msgs::msg::StringStampedProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_internal_debug_msgs::msg::Float64StampedProvider)
    if (!initDebugCalculationTimeFloatPub())
    {
        ErrorLog("failed to init ACRT::autoware_internal_debug_msgs::msg::Float64StampedProvider");
        return false;
    }
    //Initialize the service(ACRT::visualization_msgs::msg::MarkerArrayProvider)
    if (!initDebugMarkersPub())
    {
        ErrorLog("failed to init ACRT::visualization_msgs::msg::MarkerArrayProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_planning_msgs::msg::PathConsumer)
    if (!initPathSub())
    {
        ErrorLog("failed to init ACRT::autoware_planning_msgs::msg::PathConsumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_internal_debug_msgs::msg::ProcessingTimeTreeProvider)
    if (!initDebugProcessingTimeDetailPub())
    {
        ErrorLog("failed to init ACRT::autoware_internal_debug_msgs::msg::ProcessingTimeTreeProvider");
        return false;
    }
    //Initialize the service(ACRT::nav_msgs::msg::OdometryConsumer)
    if (!initEgoOdomSub())
    {
        ErrorLog("failed to init ACRT::nav_msgs::msg::OdometryConsumer");
        return false;
    }

    //Start the service(ACRT::autoware_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_traj_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::autoware_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_traj_galactic_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Start the service(ACRT::visualization_msgs::msg::MarkerArrayProvider)
    if (acfw::cm::Result::OK != m_virtual_wall_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::visualization_msgs::msg::MarkerArrayProvider");
        return false;
    }
    //Start the service(ACRT::autoware_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_debug_extended_traj_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::autoware_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Start the service(ACRT::autoware_internal_debug_msgs::msg::StringStampedProvider)
    if (acfw::cm::Result::OK != m_debug_calculation_time_str_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::autoware_internal_debug_msgs::msg::StringStampedProvider");
        return false;
    }
    //Start the service(ACRT::autoware_internal_debug_msgs::msg::Float64StampedProvider)
    if (acfw::cm::Result::OK != m_debug_calculation_time_float_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::autoware_internal_debug_msgs::msg::Float64StampedProvider");
        return false;
    }
    //Start the service(ACRT::visualization_msgs::msg::MarkerArrayProvider)
    if (acfw::cm::Result::OK != m_debug_markers_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::visualization_msgs::msg::MarkerArrayProvider");
        return false;
    }
    //Start the service(ACRT::autoware_planning_msgs::msg::PathConsumer)
    if (acfw::cm::Result::OK != m_path_sub_Consumer.start())
    {
        ErrorLog("failed to start ACRT::autoware_planning_msgs::msg::PathConsumer");
        return false;
    }
    //Start the service(ACRT::autoware_internal_debug_msgs::msg::ProcessingTimeTreeProvider)
    if (acfw::cm::Result::OK != m_debug_processing_time_detail_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::autoware_internal_debug_msgs::msg::ProcessingTimeTreeProvider");
        return false;
    }
    //Start the service(ACRT::nav_msgs::msg::OdometryConsumer)
    if (acfw::cm::Result::OK != m_ego_odom_sub_Consumer.start())
    {
        ErrorLog("failed to start ACRT::nav_msgs::msg::OdometryConsumer");
        return false;
    }

    return true;
}

//It will be called when the state of the service is changed
void Path_optimizerBase::onTrajPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Path_optimizerBase::initTrajPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("traj_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_traj_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_traj_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Path_optimizerBase::onTrajPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Path_optimizerBase::onTrajGalacticPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Path_optimizerBase::initTrajGalacticPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("traj_galactic_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_traj_galactic_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_traj_galactic_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Path_optimizerBase::onTrajGalacticPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Path_optimizerBase::onVirtualWallPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::visualization_msgs::msg::MarkerArray is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Path_optimizerBase::initVirtualWallPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("virtual_wall_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_virtual_wall_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_virtual_wall_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Path_optimizerBase::onVirtualWallPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Path_optimizerBase::onDebugExtendedTrajPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Path_optimizerBase::initDebugExtendedTrajPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_extended_traj_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_extended_traj_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_extended_traj_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Path_optimizerBase::onDebugExtendedTrajPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Path_optimizerBase::onDebugCalculationTimeStrPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_internal_debug_msgs::msg::StringStamped is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Path_optimizerBase::initDebugCalculationTimeStrPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_calculation_time_str_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_calculation_time_str_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_calculation_time_str_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Path_optimizerBase::onDebugCalculationTimeStrPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Path_optimizerBase::onDebugCalculationTimeFloatPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_internal_debug_msgs::msg::Float64Stamped is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Path_optimizerBase::initDebugCalculationTimeFloatPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_calculation_time_float_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_calculation_time_float_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_calculation_time_float_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Path_optimizerBase::onDebugCalculationTimeFloatPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Path_optimizerBase::onDebugMarkersPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::visualization_msgs::msg::MarkerArray is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Path_optimizerBase::initDebugMarkersPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_markers_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_markers_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_markers_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Path_optimizerBase::onDebugMarkersPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Path_optimizerBase::onPathSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_planning_msgs::msg::Path is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_planning_msgs::msg::Path consumer due service stopped");
        m_path_sub_Consumer.start();
    }
}


//It will be called when the message of the service is received
void Path_optimizerBase::onPathSubEvent(const core::ContextInfo&, const ACRT::autoware_planning_msgs::msg::Path*)
{
    // Sub Class Path_optimizer should override it by need
}


//It will be called when the body context is initialized
bool Path_optimizerBase::initPathSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("path_sub_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_path_sub_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_path_sub_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Path_optimizerBase::onPathSubState, *this));
        m_path_sub_Consumer.registerHandler<ACRT::autoware_planning_msgs::msg::Path>(
            utils::FunctionBuilder(&Path_optimizerBase::onPathSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Path_optimizerBase::onDebugProcessingTimeDetailPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_internal_debug_msgs::msg::ProcessingTimeTree is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Path_optimizerBase::initDebugProcessingTimeDetailPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_processing_time_detail_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_processing_time_detail_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_processing_time_detail_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Path_optimizerBase::onDebugProcessingTimeDetailPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Path_optimizerBase::onEgoOdomSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::nav_msgs::msg::Odometry is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::nav_msgs::msg::Odometry consumer due service stopped");
        m_ego_odom_sub_Consumer.start();
    }
}


//It will be called when the message of the service is received
void Path_optimizerBase::onEgoOdomSubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry*)
{
    // Sub Class Path_optimizer should override it by need
}


//It will be called when the body context is initialized
bool Path_optimizerBase::initEgoOdomSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("ego_odom_sub_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_ego_odom_sub_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_ego_odom_sub_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Path_optimizerBase::onEgoOdomSubState, *this));
        m_ego_odom_sub_Consumer.registerHandler<ACRT::nav_msgs::msg::Odometry>(
            utils::FunctionBuilder(&Path_optimizerBase::onEgoOdomSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}




}
}