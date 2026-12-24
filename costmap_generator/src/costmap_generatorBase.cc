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
#include "costmap_generatorBase.h"


namespace planning
{
namespace costmap_generator
{

//Initialize the runnable instance when it starts
bool Costmap_generatorBase::init() noexcept
{

    //Initialize the service(ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer)
    if (!initObjectssub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer");
        return false;
    }
    //Initialize the service(ACRT::sensor_msgs::msg::PointCloud2Consumer)
    if (!initPointcloudsub())
    {
        ErrorLog("failed to init ACRT::sensor_msgs::msg::PointCloud2Consumer");
        return false;
    }
    //Initialize the service(ACRT::tier4_planning_msgs::msg::ScenarioConsumer)
    if (!initScenariosub())
    {
        ErrorLog("failed to init ACRT::tier4_planning_msgs::msg::ScenarioConsumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer)
    if (!initVectormapsub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (!initGoal2sub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Initialize the service(ACRT::std_msgs::msg::BoolConsumer)
    if (!initIsinlanesub())
    {
        ErrorLog("failed to init ACRT::std_msgs::msg::BoolConsumer");
        return false;
    }
    //Initialize the service(ACRT::grid_map_msgs::msg::GridMapProvider)
    if (!initCostmappub())
    {
        ErrorLog("failed to init ACRT::grid_map_msgs::msg::GridMapProvider");
        return false;
    }
    //Initialize the service(ACRT::nav_msgs::msg::OccupancyGridProvider)
    if (!initOccupancygridpub())
    {
        ErrorLog("failed to init ACRT::nav_msgs::msg::OccupancyGridProvider");
        return false;
    }
    //Initialize the service(ACRT::nav_msgs::msg::OdometryConsumer)
    if (!initOdometrysub())
    {
        ErrorLog("failed to init ACRT::nav_msgs::msg::OdometryConsumer");
        return false;
    }
        //Initialize the service(ACRT::kq_msgs::srv::SetObjectCostmapCallee)
    if (!initObjectsService())
    {
        ErrorLog("failed to init ACRT::kq_msgs::srv::SetObjectCostmapCallee");
        return false;
    }
    //Initialize the service(ACRT::kq_msgs::srv::ClearObjectCostmapCallee)
    if (!initClearService())
    {
        ErrorLog("failed to init ACRT::kq_msgs::srv::ClearObjectCostmapCallee");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (!initGoalsub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }

    //Start the service(ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer)
    if (acfw::cm::Result::OK != m_objectsSubConsumer.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer");
        return false;
    }
    //Start the service(ACRT::sensor_msgs::msg::PointCloud2Consumer)
    if (acfw::cm::Result::OK != m_pointCloudSubConsumer.start())
    {
        ErrorLog("failed to start ACRT::sensor_msgs::msg::PointCloud2Consumer");
        return false;
    }
    //Start the service(ACRT::tier4_planning_msgs::msg::ScenarioConsumer)
    if (acfw::cm::Result::OK != m_scenarioSubConsumer.start())
    {
        ErrorLog("failed to start ACRT::tier4_planning_msgs::msg::ScenarioConsumer");
        return false;
    }
    //Start the service(ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer)
    if (acfw::cm::Result::OK != m_vectorMapSubConsumer.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (acfw::cm::Result::OK != m_goal2SubConsumer.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Start the service(ACRT::std_msgs::msg::BoolConsumer)
    if (acfw::cm::Result::OK != m_isInLaneSubConsumer.start())
    {
        ErrorLog("failed to start ACRT::std_msgs::msg::BoolConsumer");
        return false;
    }
    //Start the service(ACRT::grid_map_msgs::msg::GridMapProvider)
    if (acfw::cm::Result::OK != m_costmapPubProvider.start())
    {
        ErrorLog("failed to start ACRT::grid_map_msgs::msg::GridMapProvider");
        return false;
    }
    //Start the service(ACRT::nav_msgs::msg::OccupancyGridProvider)
    if (acfw::cm::Result::OK != m_occupancyGridPubProvider.start())
    {
        ErrorLog("failed to start ACRT::nav_msgs::msg::OccupancyGridProvider");
        return false;
    }
    //Start the service(ACRT::nav_msgs::msg::OdometryConsumer)
    if (acfw::cm::Result::OK != m_odometrySubConsumer.start())
    {
        ErrorLog("failed to start ACRT::nav_msgs::msg::OdometryConsumer");
        return false;
    }
    //Start the service(ACRT::kq_msgs::srv::SetObjectCostmapCallee)
    if (acfw::cm::Result::OK != m_objects_service_Callee.start())
    {
        ErrorLog("failed to start ACRT::kq_msgs::srv::SetObjectCostmapCallee");
        return false;
    }
    //Start the service(ACRT::kq_msgs::srv::ClearObjectCostmapCallee)
    if (acfw::cm::Result::OK != m_clear_service_Callee.start())
    {
        ErrorLog("failed to start ACRT::kq_msgs::srv::ClearObjectCostmapCallee");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (acfw::cm::Result::OK != m_goalSubConsumer.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }

    return true;
}

//It will be called when the state of the service is changed
void Costmap_generatorBase::onObjectssubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_perception_msgs::msg::PredictedObjects is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_perception_msgs::msg::PredictedObjects consumer due service stopped");
        m_objectsSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Costmap_generatorBase::onObjectssubEvent(const core::ContextInfo&, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects*)
{
    // Sub Class Costmap_generator should override it by need
}


//It will be called when the body context is initialized
bool Costmap_generatorBase::initObjectssub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("ObjectsSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_objectsSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_objectsSubConsumer.enableStateInSchedule();
        m_objectsSubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_objectsSubConsumer.setPriority(comm::Priority::Medium);
        m_objectsSubConsumer.setWeight(1);
        m_objectsSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Costmap_generatorBase::onObjectssubState, *this));
        m_objectsSubConsumer.registerHandler<ACRT::autoware_auto_perception_msgs::msg::PredictedObjects>(
            utils::FunctionBuilder(&Costmap_generatorBase::onObjectssubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Costmap_generatorBase::onPointcloudsubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::sensor_msgs::msg::PointCloud2 is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::sensor_msgs::msg::PointCloud2 consumer due service stopped");
        m_pointCloudSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Costmap_generatorBase::onPointcloudsubEvent(const core::ContextInfo&, const ACRT::sensor_msgs::msg::PointCloud2*)
{
    // Sub Class Costmap_generator should override it by need
}


//It will be called when the body context is initialized
bool Costmap_generatorBase::initPointcloudsub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("PointCloudSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_pointCloudSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pointCloudSubConsumer.enableStateInSchedule();
        m_pointCloudSubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_pointCloudSubConsumer.setPriority(comm::Priority::Medium);
        m_pointCloudSubConsumer.setWeight(1);
        m_pointCloudSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Costmap_generatorBase::onPointcloudsubState, *this));
        m_pointCloudSubConsumer.registerHandler<ACRT::sensor_msgs::msg::PointCloud2>(
            utils::FunctionBuilder(&Costmap_generatorBase::onPointcloudsubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Costmap_generatorBase::onScenariosubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::tier4_planning_msgs::msg::Scenario is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::tier4_planning_msgs::msg::Scenario consumer due service stopped");
        m_scenarioSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Costmap_generatorBase::onScenariosubEvent(const core::ContextInfo&, const ACRT::tier4_planning_msgs::msg::Scenario*)
{
    // Sub Class Costmap_generator should override it by need
}


//It will be called when the body context is initialized
bool Costmap_generatorBase::initScenariosub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("ScenarioSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_scenarioSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_scenarioSubConsumer.enableStateInSchedule();
        m_scenarioSubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_scenarioSubConsumer.setPriority(comm::Priority::Medium);
        m_scenarioSubConsumer.setWeight(1);
        m_scenarioSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Costmap_generatorBase::onScenariosubState, *this));
        m_scenarioSubConsumer.registerHandler<ACRT::tier4_planning_msgs::msg::Scenario>(
            utils::FunctionBuilder(&Costmap_generatorBase::onScenariosubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Costmap_generatorBase::onVectormapsubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_mapping_msgs::msg::HADMapBin is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_mapping_msgs::msg::HADMapBin consumer due service stopped");
        m_vectorMapSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Costmap_generatorBase::onVectormapsubEvent(const core::ContextInfo&, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin*)
{
    // Sub Class Costmap_generator should override it by need
}


//It will be called when the body context is initialized
bool Costmap_generatorBase::initVectormapsub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("VectorMapSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_vectorMapSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_vectorMapSubConsumer.enableStateInSchedule();
        m_vectorMapSubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_vectorMapSubConsumer.setPriority(comm::Priority::Medium);
        m_vectorMapSubConsumer.setWeight(1);
        m_vectorMapSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Costmap_generatorBase::onVectormapsubState, *this));
        m_vectorMapSubConsumer.registerHandler<ACRT::autoware_auto_mapping_msgs::msg::HADMapBin>(
            utils::FunctionBuilder(&Costmap_generatorBase::onVectormapsubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Costmap_generatorBase::onGoal2subState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::geometry_msgs::msg::PoseStamped consumer due service stopped");
        m_goal2SubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Costmap_generatorBase::onGoal2subEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped*)
{
    // Sub Class Costmap_generator should override it by need
}


//It will be called when the body context is initialized
bool Costmap_generatorBase::initGoal2sub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("Goal2Sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_goal2SubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_goal2SubConsumer.enableStateInSchedule();
        m_goal2SubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_goal2SubConsumer.setPriority(comm::Priority::Medium);
        m_goal2SubConsumer.setWeight(1);
        m_goal2SubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Costmap_generatorBase::onGoal2subState, *this));
        m_goal2SubConsumer.registerHandler<ACRT::geometry_msgs::msg::PoseStamped>(
            utils::FunctionBuilder(&Costmap_generatorBase::onGoal2subEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Costmap_generatorBase::onIsinlanesubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::std_msgs::msg::Bool is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::std_msgs::msg::Bool consumer due service stopped");
        m_isInLaneSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Costmap_generatorBase::onIsinlanesubEvent(const core::ContextInfo&, const ACRT::std_msgs::msg::Bool*)
{
    // Sub Class Costmap_generator should override it by need
}


//It will be called when the body context is initialized
bool Costmap_generatorBase::initIsinlanesub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("IsInLaneSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_isInLaneSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_isInLaneSubConsumer.enableStateInSchedule();
        m_isInLaneSubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_isInLaneSubConsumer.setPriority(comm::Priority::Medium);
        m_isInLaneSubConsumer.setWeight(1);
        m_isInLaneSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Costmap_generatorBase::onIsinlanesubState, *this));
        m_isInLaneSubConsumer.registerHandler<ACRT::std_msgs::msg::Bool>(
            utils::FunctionBuilder(&Costmap_generatorBase::onIsinlanesubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Costmap_generatorBase::onCostmappubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::grid_map_msgs::msg::GridMap is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Costmap_generatorBase::initCostmappub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("CostmapPub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_costmapPubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_costmapPubProvider.enableStateInSchedule();
        m_costmapPubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_costmapPubProvider.setPriority(comm::Priority::Medium);
        m_costmapPubProvider.setWeight(1);
        m_costmapPubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Costmap_generatorBase::onCostmappubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Costmap_generatorBase::onOccupancygridpubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::nav_msgs::msg::OccupancyGrid is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Costmap_generatorBase::initOccupancygridpub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("OccupancyGridPub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_occupancyGridPubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_occupancyGridPubProvider.enableStateInSchedule();
        m_occupancyGridPubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_occupancyGridPubProvider.setPriority(comm::Priority::Medium);
        m_occupancyGridPubProvider.setWeight(1);
        m_occupancyGridPubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Costmap_generatorBase::onOccupancygridpubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}

//It will be called when the state of the service is changed
void Costmap_generatorBase::onOdometrysubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::nav_msgs::msg::Odometry is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::nav_msgs::msg::Odometry consumer due service stopped");
        m_odometrySubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Costmap_generatorBase::onOdometrysubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry*)
{
    // Sub Class Costmap_generator should override it by need
}


//It will be called when the body context is initialized
bool Costmap_generatorBase::initOdometrysub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("OdometrySub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_odometrySubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_odometrySubConsumer.enableStateInSchedule();
        m_odometrySubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_odometrySubConsumer.setPriority(comm::Priority::Medium);
        m_odometrySubConsumer.setWeight(1);
        m_odometrySubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Costmap_generatorBase::onOdometrysubState, *this));
        m_odometrySubConsumer.registerHandler<ACRT::nav_msgs::msg::Odometry>(
            utils::FunctionBuilder(&Costmap_generatorBase::onOdometrysubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}

//It will be called when the state of the service(ACRT::kq_msgs::srv::SetObjectCostmapCallee) is changed
void Costmap_generatorBase::onObjectsServiceState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:MethodCallee ACRT::kq_msgs::srv::SetObjectCostmap is called with state = %d.", static_cast<int>(state));
}


//It will be called when the caller calls this method(ACRT::kq_msgs::srv::SetObjectCostmapCallee)
void Costmap_generatorBase::onCallMethodObjectsService(const core::ContextInfo&, acfw::cm::Id callRef, const ACRT::kq_msgs::srv::SetObjectCostmapParams* param)
{
    // Sub Class Costmap_generator should override it by need
}


//It will be called when the body context is initialized
bool Costmap_generatorBase::initObjectsService()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("objects_service_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("callee spec is %s.", spec);
    auto res = m_objects_service_Callee.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_objects_service_Callee.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Costmap_generatorBase::onObjectsServiceState, *this));
        m_objects_service_Callee.registerHandler<ACRT::kq_msgs::srv::SetObjectCostmapParams>(utils::FunctionBuilder(&Costmap_generatorBase::onCallMethodObjectsService, *this));
    }
    else
    {
        ErrorLog("Fails to create method callee service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service(ACRT::kq_msgs::srv::ClearObjectCostmapCallee) is changed
void Costmap_generatorBase::onClearServiceState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:MethodCallee ACRT::kq_msgs::srv::ClearObjectCostmap is called with state = %d.", static_cast<int>(state));
}


//It will be called when the caller calls this method(ACRT::kq_msgs::srv::ClearObjectCostmapCallee)
void Costmap_generatorBase::onCallMethodClearService(const core::ContextInfo&, acfw::cm::Id callRef, const ACRT::kq_msgs::srv::ClearObjectCostmapParams* param)
{
    // Sub Class Costmap_generator should override it by need
}


//It will be called when the body context is initialized
bool Costmap_generatorBase::initClearService()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("clear_service_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("callee spec is %s.", spec);
    auto res = m_clear_service_Callee.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_clear_service_Callee.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Costmap_generatorBase::onClearServiceState, *this));
        m_clear_service_Callee.registerHandler<ACRT::kq_msgs::srv::ClearObjectCostmapParams>(utils::FunctionBuilder(&Costmap_generatorBase::onCallMethodClearService, *this));
    }
    else
    {
        ErrorLog("Fails to create method callee service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Costmap_generatorBase::onGoalsubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::geometry_msgs::msg::PoseStamped consumer due service stopped");
        m_goalSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Costmap_generatorBase::onGoalsubEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped*)
{
    // Sub Class Costmap_generator should override it by need
}


//It will be called when the body context is initialized
bool Costmap_generatorBase::initGoalsub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("GoalSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_goalSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_goalSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Costmap_generatorBase::onGoalsubState, *this));
        m_goalSubConsumer.registerHandler<ACRT::geometry_msgs::msg::PoseStamped>(
            utils::FunctionBuilder(&Costmap_generatorBase::onGoalsubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}

}
}