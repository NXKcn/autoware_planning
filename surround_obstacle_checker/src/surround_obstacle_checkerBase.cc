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
#include "surround_obstacle_checkerBase.h"





namespace wch_design
{
namespace planning
{

// Service wrapper classes
Surround_obstacle_checkerBase::~Surround_obstacle_checkerBase() noexcept = default;
Surround_obstacle_checkerBase::Surround_obstacle_checkerBase(RunnableId runnableId, std::string runnableConfig)
  : Runnable(runnableId, runnableConfig)
{
}
//Initialize the runnable instance when it starts
bool Surround_obstacle_checkerBase::init() noexcept
{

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
    //Initialize the service(ACRT::sensor_msgs::msg::PointCloud2Consumer)
    if (!initPointcloudSub())
    {
        ErrorLog("failed to init ACRT::sensor_msgs::msg::PointCloud2Consumer");
        return false;
    }
    //Initialize the service(ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider)
    if (!initClearVelocityLimitPub())
    {
        ErrorLog("failed to init ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider");
        return false;
    }
    //Initialize the service(ACRT::tier4_planning_msgs::msg::VelocityLimitProvider)
    if (!initMaxVelocityCandidatesPub())
    {
        ErrorLog("failed to init ACRT::tier4_planning_msgs::msg::VelocityLimitProvider");
        return false;
    }
    //Initialize the service(ACRT::diagnostic_msgs::msg::DiagnosticStatusProvider)
    if (!initNoStartReasonPub())
    {
        ErrorLog("failed to init ACRT::diagnostic_msgs::msg::DiagnosticStatusProvider");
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
    //Start the service(ACRT::sensor_msgs::msg::PointCloud2Consumer)
    if (acfw::cm::Result::OK != m_pointcloud_subConsumer.start())
    {
        ErrorLog("failed to start ACRT::sensor_msgs::msg::PointCloud2Consumer");
        return false;
    }
    //Start the service(ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider)
    if (acfw::cm::Result::OK != m_clear_velocity_limit_pubProvider.start())
    {
        ErrorLog("failed to start ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider");
        return false;
    }
    //Start the service(ACRT::tier4_planning_msgs::msg::VelocityLimitProvider)
    if (acfw::cm::Result::OK != m_max_velocity_candidates_pubProvider.start())
    {
        ErrorLog("failed to start ACRT::tier4_planning_msgs::msg::VelocityLimitProvider");
        return false;
    }
    //Start the service(ACRT::diagnostic_msgs::msg::DiagnosticStatusProvider)
    if (acfw::cm::Result::OK != m_no_start_reason_pubProvider.start())
    {
        ErrorLog("failed to start ACRT::diagnostic_msgs::msg::DiagnosticStatusProvider");
        return false;
    }

    return true;
}

//It will be called when the state of the service is changed
void Surround_obstacle_checkerBase::onOdomSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::nav_msgs::msg::Odometry is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::nav_msgs::msg::Odometry consumer due service stopped");
        m_odom_subConsumer.start();
    }
}


//It will be called when the message of the service is received
void Surround_obstacle_checkerBase::onOdomSubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry*)
{
    // Sub Class Surround_obstacle_checker should override it by need
}


//It will be called when the body context is initialized
bool Surround_obstacle_checkerBase::initOdomSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("odom_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_odom_subConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_odom_subConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Surround_obstacle_checkerBase::onOdomSubState, *this));
        m_odom_subConsumer.registerHandler<ACRT::nav_msgs::msg::Odometry>(
            utils::FunctionBuilder(&Surround_obstacle_checkerBase::onOdomSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Surround_obstacle_checkerBase::onObjectsSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_perception_msgs::msg::PredictedObjects is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_perception_msgs::msg::PredictedObjects consumer due service stopped");
        m_objects_subConsumer.start();
    }
}


//It will be called when the message of the service is received
void Surround_obstacle_checkerBase::onObjectsSubEvent(const core::ContextInfo&, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects*)
{
    // Sub Class Surround_obstacle_checker should override it by need
}


//It will be called when the body context is initialized
bool Surround_obstacle_checkerBase::initObjectsSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("objects_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_objects_subConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_objects_subConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Surround_obstacle_checkerBase::onObjectsSubState, *this));
        m_objects_subConsumer.registerHandler<ACRT::autoware_auto_perception_msgs::msg::PredictedObjects>(
            utils::FunctionBuilder(&Surround_obstacle_checkerBase::onObjectsSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Surround_obstacle_checkerBase::onPointcloudSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::sensor_msgs::msg::PointCloud2 is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::sensor_msgs::msg::PointCloud2 consumer due service stopped");
        m_pointcloud_subConsumer.start();
    }
}


//It will be called when the message of the service is received
void Surround_obstacle_checkerBase::onPointcloudSubEvent(const core::ContextInfo&, const ACRT::sensor_msgs::msg::PointCloud2*)
{
    // Sub Class Surround_obstacle_checker should override it by need
}


//It will be called when the body context is initialized
bool Surround_obstacle_checkerBase::initPointcloudSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pointcloud_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_pointcloud_subConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pointcloud_subConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Surround_obstacle_checkerBase::onPointcloudSubState, *this));
        m_pointcloud_subConsumer.registerHandler<ACRT::sensor_msgs::msg::PointCloud2>(
            utils::FunctionBuilder(&Surround_obstacle_checkerBase::onPointcloudSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Surround_obstacle_checkerBase::onClearVelocityLimitPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Surround_obstacle_checkerBase::initClearVelocityLimitPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("clear_velocity_limit_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_clear_velocity_limit_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_clear_velocity_limit_pubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Surround_obstacle_checkerBase::onClearVelocityLimitPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Surround_obstacle_checkerBase::onMaxVelocityCandidatesPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::tier4_planning_msgs::msg::VelocityLimit is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Surround_obstacle_checkerBase::initMaxVelocityCandidatesPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("max_velocity_candidates_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_max_velocity_candidates_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_max_velocity_candidates_pubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Surround_obstacle_checkerBase::onMaxVelocityCandidatesPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Surround_obstacle_checkerBase::onNoStartReasonPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::diagnostic_msgs::msg::DiagnosticStatus is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Surround_obstacle_checkerBase::initNoStartReasonPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("no_start_reason_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_no_start_reason_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_no_start_reason_pubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Surround_obstacle_checkerBase::onNoStartReasonPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}




}
}