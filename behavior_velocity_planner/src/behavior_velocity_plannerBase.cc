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
#include "behavior_velocity_plannerBase.h"


#include "autoware_auto_perception_msgs_ros2_event.h"
        
#include "sensor_msgs_ros2_event.h"
        
#include "nav_msgs_ros2_event.h"
        
#include "geometry_msgs_ros2_event.h"
        
#include "tier4_api_msgs_ros2_event.h"
        
#include "tier4_planning_msgs_ros2_event.h"
        
#include "autoware_auto_planning_msgs_ros2_event.h"
        
#include "diagnostic_msgs_ros2_event.h"
        
#include "visualization_msgs_ros2_event.h"
        
#include "autoware_planning_msgs_ros2_event.h"
        
#include "autoware_auto_mapping_msgs_ros2_event.h"
        
#include "tier4_v2x_msgs_ros2_event.h"
        
#include "tier4_system_msgs_ros2_method.h"
        




namespace wch_design
{
namespace planning
{

Behavior_velocity_plannerBase::~Behavior_velocity_plannerBase() noexcept = default;
Behavior_velocity_plannerBase::Behavior_velocity_plannerBase(RunnableId runnableId, std::string runnableConfig)
  : Runnable(runnableId, runnableConfig)
{
    m_sub_predicted_objectsConsumer = std::make_unique<comm::SOAService<ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer>>();
    m_sub_no_ground_pointcloudConsumer = std::make_unique<comm::SOAService<ACRT::sensor_msgs::msg::PointCloud2Consumer>>();
    m_sub_vehicle_odometryConsumer = std::make_unique<comm::SOAService<ACRT::nav_msgs::msg::OdometryConsumer>>();
    m_sub_accelerationConsumer = std::make_unique<comm::SOAService<ACRT::geometry_msgs::msg::AccelWithCovarianceStampedConsumer>>();
    m_sub_traffic_signalsConsumer = std::make_unique<comm::SOAService<ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArrayConsumer>>();
    m_sub_external_crosswalk_statesConsumer = std::make_unique<comm::SOAService<ACRT::tier4_api_msgs::msg::CrosswalkStatusConsumer>>();
    m_sub_external_intersection_statesConsumer = std::make_unique<comm::SOAService<ACRT::tier4_api_msgs::msg::IntersectionStatusConsumer>>();
    m_sub_external_velocity_limitConsumer = std::make_unique<comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer>>();
    m_sub_external_traffic_signalsConsumer = std::make_unique<comm::SOAService<ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArrayConsumer>>();
    m_sub_occupancy_gridConsumer = std::make_unique<comm::SOAService<ACRT::nav_msgs::msg::OccupancyGridConsumer>>();
    m_path_pubProvider = std::make_unique<comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::PathProvider>>();
    m_stop_reason_diag_pubProvider = std::make_unique<comm::SOAService<ACRT::diagnostic_msgs::msg::DiagnosticStatusProvider>>();
    m_debug_viz_pubProvider = std::make_unique<comm::SOAService<ACRT::visualization_msgs::msg::MarkerArrayProvider>>();
    m_humble_path_pubProvider = std::make_unique<comm::SOAService<ACRT::autoware_planning_msgs::msg::PathProvider>>();
    m_sub_path_with_lane_idConsumer = std::make_unique<comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::PathWithLaneIdConsumer>>();
    m_sub_lanelet_mapConsumer = std::make_unique<comm::SOAService<ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer>>();
    m_sub_virtual_traffic_light_statesConsumer = std::make_unique<comm::SOAService<ACRT::tier4_v2x_msgs::msg::VirtualTrafficLightStateArrayConsumer>>();
    m_pub_clear_vel_limitProvider = std::make_unique<comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider>>();
    m_sub_routeConsumer = std::make_unique<comm::SOAService<ACRT::autoware_planning_msgs::msg::LaneletRouteConsumer>>();
    m_mrm_service_operationCallee = std::make_unique<comm::SOAService<ACRT::tier4_system_msgs::srv::OperateMrmCallee>>();

}
//Initialize the runnable instance when it starts
bool Behavior_velocity_plannerBase::init() noexcept
{

    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::PathWithLaneIdConsumer)
    if (!initSubPathWithLaneId())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::PathWithLaneIdConsumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer)
    if (!initSubPredictedObjects())
    {
        ErrorLog("failed to init ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer");
        return false;
    }
    //Initialize the service(ACRT::sensor_msgs::msg::PointCloud2Consumer)
    if (!initSubNoGroundPointcloud())
    {
        ErrorLog("failed to init ACRT::sensor_msgs::msg::PointCloud2Consumer");
        return false;
    }
    //Initialize the service(ACRT::nav_msgs::msg::OdometryConsumer)
    if (!initSubVehicleOdometry())
    {
        ErrorLog("failed to init ACRT::nav_msgs::msg::OdometryConsumer");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::AccelWithCovarianceStampedConsumer)
    if (!initSubAcceleration())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::AccelWithCovarianceStampedConsumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArrayConsumer)
    if (!initSubTrafficSignals())
    {
        ErrorLog("failed to init ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArrayConsumer");
        return false;
    }
    //Initialize the service(ACRT::tier4_api_msgs::msg::CrosswalkStatusConsumer)
    if (!initSubExternalCrosswalkStates())
    {
        ErrorLog("failed to init ACRT::tier4_api_msgs::msg::CrosswalkStatusConsumer");
        return false;
    }
    //Initialize the service(ACRT::tier4_api_msgs::msg::IntersectionStatusConsumer)
    if (!initSubExternalIntersectionStates())
    {
        ErrorLog("failed to init ACRT::tier4_api_msgs::msg::IntersectionStatusConsumer");
        return false;
    }
    //Initialize the service(ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer)
    if (!initSubExternalVelocityLimit())
    {
        ErrorLog("failed to init ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArrayConsumer)
    if (!initSubExternalTrafficSignals())
    {
        ErrorLog("failed to init ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArrayConsumer");
        return false;
    }
    //Initialize the service(ACRT::nav_msgs::msg::OccupancyGridConsumer)
    if (!initSubOccupancyGrid())
    {
        ErrorLog("failed to init ACRT::nav_msgs::msg::OccupancyGridConsumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::PathProvider)
    if (!initPathPub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::PathProvider");
        return false;
    }
    //Initialize the service(ACRT::diagnostic_msgs::msg::DiagnosticStatusProvider)
    if (!initStopReasonDiagPub())
    {
        ErrorLog("failed to init ACRT::diagnostic_msgs::msg::DiagnosticStatusProvider");
        return false;
    }
    //Initialize the service(ACRT::visualization_msgs::msg::MarkerArrayProvider)
    if (!initDebugVizPub())
    {
        ErrorLog("failed to init ACRT::visualization_msgs::msg::MarkerArrayProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer)
    if (!initSubLaneletMap())
    {
        ErrorLog("failed to init ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer");
        return false;
    }
    //Initialize the service(ACRT::tier4_v2x_msgs::msg::VirtualTrafficLightStateArrayConsumer)
    if (!initSubVirtualTrafficLightStates())
    {
        ErrorLog("failed to init ACRT::tier4_v2x_msgs::msg::VirtualTrafficLightStateArrayConsumer");
        return false;
    }
    //Initialize the service(ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider)
    if (!initPubClearVelLimit())
    {
        ErrorLog("failed to init ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider");
        return false;
    }
    //Initialize the service(ACRT::tier4_system_msgs::srv::OperateMrmCallee)
    if (!initMrmServiceOperation())
    {
        ErrorLog("failed to init ACRT::tier4_system_msgs::srv::OperateMrmCallee");
        return false;
    }
    //Initialize the service(ACRT::autoware_planning_msgs::msg::LaneletRouteConsumer)
    if (!initSubRoute())
    {
        ErrorLog("failed to init ACRT::autoware_planning_msgs::msg::LaneletRouteConsumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_planning_msgs::msg::PathProvider)
    if (!initHumblePathPub())
    {
        ErrorLog("failed to init ACRT::autoware_planning_msgs::msg::PathProvider");
        return false;
    }
    
    //Start the service(ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer)
    if (acfw::cm::Result::OK != m_sub_predicted_objectsConsumer->start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer");
        return false;
    }
    //Start the service(ACRT::sensor_msgs::msg::PointCloud2Consumer)
    if (acfw::cm::Result::OK != m_sub_no_ground_pointcloudConsumer->start())
    {
        ErrorLog("failed to start ACRT::sensor_msgs::msg::PointCloud2Consumer");
        return false;
    }
    //Start the service(ACRT::nav_msgs::msg::OdometryConsumer)
    if (acfw::cm::Result::OK != m_sub_vehicle_odometryConsumer->start())
    {
        ErrorLog("failed to start ACRT::nav_msgs::msg::OdometryConsumer");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::AccelWithCovarianceStampedConsumer)
    if (acfw::cm::Result::OK != m_sub_accelerationConsumer->start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::AccelWithCovarianceStampedConsumer");
        return false;
    }
    //Start the service(ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArrayConsumer)
    if (acfw::cm::Result::OK != m_sub_traffic_signalsConsumer->start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArrayConsumer");
        return false;
    }
    //Start the service(ACRT::tier4_api_msgs::msg::CrosswalkStatusConsumer)
    if (acfw::cm::Result::OK != m_sub_external_crosswalk_statesConsumer->start())
    {
        ErrorLog("failed to start ACRT::tier4_api_msgs::msg::CrosswalkStatusConsumer");
        return false;
    }
    //Start the service(ACRT::tier4_api_msgs::msg::IntersectionStatusConsumer)
    if (acfw::cm::Result::OK != m_sub_external_intersection_statesConsumer->start())
    {
        ErrorLog("failed to start ACRT::tier4_api_msgs::msg::IntersectionStatusConsumer");
        return false;
    }
    //Start the service(ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer)
    if (acfw::cm::Result::OK != m_sub_external_velocity_limitConsumer->start())
    {
        ErrorLog("failed to start ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer");
        return false;
    }
    //Start the service(ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArrayConsumer)
    if (acfw::cm::Result::OK != m_sub_external_traffic_signalsConsumer->start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArrayConsumer");
        return false;
    }
    //Start the service(ACRT::nav_msgs::msg::OccupancyGridConsumer)
    if (acfw::cm::Result::OK != m_sub_occupancy_gridConsumer->start())
    {
        ErrorLog("failed to start ACRT::nav_msgs::msg::OccupancyGridConsumer");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::PathProvider)
    if (acfw::cm::Result::OK != m_path_pubProvider->start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::PathProvider");
        return false;
    }
    //Start the service(ACRT::diagnostic_msgs::msg::DiagnosticStatusProvider)
    if (acfw::cm::Result::OK != m_stop_reason_diag_pubProvider->start())
    {
        ErrorLog("failed to start ACRT::diagnostic_msgs::msg::DiagnosticStatusProvider");
        return false;
    }
    //Start the service(ACRT::visualization_msgs::msg::MarkerArrayProvider)
    if (acfw::cm::Result::OK != m_debug_viz_pubProvider->start())
    {
        ErrorLog("failed to start ACRT::visualization_msgs::msg::MarkerArrayProvider");
        return false;
    }
    //Start the service(ACRT::autoware_planning_msgs::msg::PathProvider)
    if (acfw::cm::Result::OK != m_humble_path_pubProvider->start())
    {
        ErrorLog("failed to start ACRT::autoware_planning_msgs::msg::PathProvider");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::PathWithLaneIdConsumer)
    if (acfw::cm::Result::OK != m_sub_path_with_lane_idConsumer->start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::PathWithLaneIdConsumer");
        return false;
    }
    //Start the service(ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer)
    if (acfw::cm::Result::OK != m_sub_lanelet_mapConsumer->start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer");
        return false;
    }
    //Start the service(ACRT::tier4_v2x_msgs::msg::VirtualTrafficLightStateArrayConsumer)
    if (acfw::cm::Result::OK != m_sub_virtual_traffic_light_statesConsumer->start())
    {
        ErrorLog("failed to start ACRT::tier4_v2x_msgs::msg::VirtualTrafficLightStateArrayConsumer");
        return false;
    }
    //Start the service(ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider)
    if (acfw::cm::Result::OK != m_pub_clear_vel_limitProvider->start())
    {
        ErrorLog("failed to start ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider");
        return false;
    }
    //Start the service(ACRT::tier4_system_msgs::srv::OperateMrmCallee)
    if (acfw::cm::Result::OK != m_mrm_service_operationCallee->start())
    {
        ErrorLog("failed to start ACRT::tier4_system_msgs::srv::OperateMrmCallee");
        return false;
    }
    //Start the service(ACRT::autoware_planning_msgs::msg::LaneletRouteConsumer)
    if (acfw::cm::Result::OK != m_sub_routeConsumer->start())
    {
        ErrorLog("failed to start ACRT::autoware_planning_msgs::msg::LaneletRouteConsumer");
        return false;
    }

    return true;
}

//It will be called when the state of the service is changed
void Behavior_velocity_plannerBase::onSubPredictedObjectsState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_perception_msgs::msg::PredictedObjects is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_perception_msgs::msg::PredictedObjects consumer due service stopped");
        m_sub_predicted_objectsConsumer->start();
    }
}


//It will be called when the message of the service is received
void Behavior_velocity_plannerBase::onSubPredictedObjectsEvent(const core::ContextInfo&, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects*)
{
    // Sub Class Behavior_velocity_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_velocity_plannerBase::initSubPredictedObjects()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_predicted_objects",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_predicted_objectsConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_predicted_objectsConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubPredictedObjectsState, *this));
        m_sub_predicted_objectsConsumer->registerHandler<ACRT::autoware_auto_perception_msgs::msg::PredictedObjects>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubPredictedObjectsEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_velocity_plannerBase::onSubNoGroundPointcloudState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::sensor_msgs::msg::PointCloud2 is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::sensor_msgs::msg::PointCloud2 consumer due service stopped");
        m_sub_no_ground_pointcloudConsumer->start();
    }
}


//It will be called when the message of the service is received
void Behavior_velocity_plannerBase::onSubNoGroundPointcloudEvent(const core::ContextInfo&, const ACRT::sensor_msgs::msg::PointCloud2*)
{
    // Sub Class Behavior_velocity_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_velocity_plannerBase::initSubNoGroundPointcloud()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_no_ground_pointcloud",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_no_ground_pointcloudConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_no_ground_pointcloudConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubNoGroundPointcloudState, *this));
        m_sub_no_ground_pointcloudConsumer->registerHandler<ACRT::sensor_msgs::msg::PointCloud2>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubNoGroundPointcloudEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_velocity_plannerBase::onSubVehicleOdometryState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::nav_msgs::msg::Odometry is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::nav_msgs::msg::Odometry consumer due service stopped");
        m_sub_vehicle_odometryConsumer->start();
    }
}


//It will be called when the message of the service is received
void Behavior_velocity_plannerBase::onSubVehicleOdometryEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry*)
{
    // Sub Class Behavior_velocity_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_velocity_plannerBase::initSubVehicleOdometry()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_vehicle_odometry",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_vehicle_odometryConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_vehicle_odometryConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubVehicleOdometryState, *this));
        m_sub_vehicle_odometryConsumer->registerHandler<ACRT::nav_msgs::msg::Odometry>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubVehicleOdometryEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_velocity_plannerBase::onSubAccelerationState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::geometry_msgs::msg::AccelWithCovarianceStamped is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::geometry_msgs::msg::AccelWithCovarianceStamped consumer due service stopped");
        m_sub_accelerationConsumer->start();
    }
}


//It will be called when the message of the service is received
void Behavior_velocity_plannerBase::onSubAccelerationEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::AccelWithCovarianceStamped*)
{
    // Sub Class Behavior_velocity_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_velocity_plannerBase::initSubAcceleration()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_acceleration",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_accelerationConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_accelerationConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubAccelerationState, *this));
        m_sub_accelerationConsumer->registerHandler<ACRT::geometry_msgs::msg::AccelWithCovarianceStamped>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubAccelerationEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_velocity_plannerBase::onSubTrafficSignalsState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArray is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArray consumer due service stopped");
        m_sub_traffic_signalsConsumer->start();
    }
}


//It will be called when the message of the service is received
void Behavior_velocity_plannerBase::onSubTrafficSignalsEvent(const core::ContextInfo&, const ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArray*)
{
    // Sub Class Behavior_velocity_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_velocity_plannerBase::initSubTrafficSignals()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_traffic_signals",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_traffic_signalsConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_traffic_signalsConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubTrafficSignalsState, *this));
        m_sub_traffic_signalsConsumer->registerHandler<ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArray>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubTrafficSignalsEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_velocity_plannerBase::onSubExternalCrosswalkStatesState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::tier4_api_msgs::msg::CrosswalkStatus is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::tier4_api_msgs::msg::CrosswalkStatus consumer due service stopped");
        m_sub_external_crosswalk_statesConsumer->start();
    }
}


//It will be called when the message of the service is received
void Behavior_velocity_plannerBase::onSubExternalCrosswalkStatesEvent(const core::ContextInfo&, const ACRT::tier4_api_msgs::msg::CrosswalkStatus*)
{
    // Sub Class Behavior_velocity_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_velocity_plannerBase::initSubExternalCrosswalkStates()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_external_crosswalk_states",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_external_crosswalk_statesConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_external_crosswalk_statesConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubExternalCrosswalkStatesState, *this));
        m_sub_external_crosswalk_statesConsumer->registerHandler<ACRT::tier4_api_msgs::msg::CrosswalkStatus>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubExternalCrosswalkStatesEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_velocity_plannerBase::onSubExternalIntersectionStatesState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::tier4_api_msgs::msg::IntersectionStatus is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::tier4_api_msgs::msg::IntersectionStatus consumer due service stopped");
        m_sub_external_intersection_statesConsumer->start();
    }
}


//It will be called when the message of the service is received
void Behavior_velocity_plannerBase::onSubExternalIntersectionStatesEvent(const core::ContextInfo&, const ACRT::tier4_api_msgs::msg::IntersectionStatus*)
{
    // Sub Class Behavior_velocity_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_velocity_plannerBase::initSubExternalIntersectionStates()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_external_intersection_states",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_external_intersection_statesConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_external_intersection_statesConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubExternalIntersectionStatesState, *this));
        m_sub_external_intersection_statesConsumer->registerHandler<ACRT::tier4_api_msgs::msg::IntersectionStatus>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubExternalIntersectionStatesEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_velocity_plannerBase::onSubExternalVelocityLimitState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::tier4_planning_msgs::msg::VelocityLimit is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::tier4_planning_msgs::msg::VelocityLimit consumer due service stopped");
        m_sub_external_velocity_limitConsumer->start();
    }
}


//It will be called when the message of the service is received
void Behavior_velocity_plannerBase::onSubExternalVelocityLimitEvent(const core::ContextInfo&, const ACRT::tier4_planning_msgs::msg::VelocityLimit*)
{
    // Sub Class Behavior_velocity_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_velocity_plannerBase::initSubExternalVelocityLimit()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_external_velocity_limit",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_external_velocity_limitConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_external_velocity_limitConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubExternalVelocityLimitState, *this));
        m_sub_external_velocity_limitConsumer->registerHandler<ACRT::tier4_planning_msgs::msg::VelocityLimit>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubExternalVelocityLimitEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_velocity_plannerBase::onSubExternalTrafficSignalsState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArray is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArray consumer due service stopped");
        m_sub_external_traffic_signalsConsumer->start();
    }
}


//It will be called when the message of the service is received
void Behavior_velocity_plannerBase::onSubExternalTrafficSignalsEvent(const core::ContextInfo&, const ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArray*)
{
    // Sub Class Behavior_velocity_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_velocity_plannerBase::initSubExternalTrafficSignals()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_external_traffic_signals",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_external_traffic_signalsConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_external_traffic_signalsConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubExternalTrafficSignalsState, *this));
        m_sub_external_traffic_signalsConsumer->registerHandler<ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArray>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubExternalTrafficSignalsEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_velocity_plannerBase::onSubOccupancyGridState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::nav_msgs::msg::OccupancyGrid is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::nav_msgs::msg::OccupancyGrid consumer due service stopped");
        m_sub_occupancy_gridConsumer->start();
    }
}


//It will be called when the message of the service is received
void Behavior_velocity_plannerBase::onSubOccupancyGridEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::OccupancyGrid*)
{
    // Sub Class Behavior_velocity_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_velocity_plannerBase::initSubOccupancyGrid()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_occupancy_grid",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_occupancy_gridConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_occupancy_gridConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubOccupancyGridState, *this));
        m_sub_occupancy_gridConsumer->registerHandler<ACRT::nav_msgs::msg::OccupancyGrid>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubOccupancyGridEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_velocity_plannerBase::onPathPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_planning_msgs::msg::Path is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Behavior_velocity_plannerBase::initPathPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("path_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_path_pubProvider->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_path_pubProvider->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onPathPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_velocity_plannerBase::onStopReasonDiagPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::diagnostic_msgs::msg::DiagnosticStatus is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Behavior_velocity_plannerBase::initStopReasonDiagPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("stop_reason_diag_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_stop_reason_diag_pubProvider->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_stop_reason_diag_pubProvider->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onStopReasonDiagPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_velocity_plannerBase::onDebugVizPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::visualization_msgs::msg::MarkerArray is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Behavior_velocity_plannerBase::initDebugVizPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_viz_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_viz_pubProvider->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_viz_pubProvider->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onDebugVizPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_velocity_plannerBase::onHumblePathPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_planning_msgs::msg::Path is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Behavior_velocity_plannerBase::initHumblePathPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("humble_path_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_humble_path_pubProvider->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_humble_path_pubProvider->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onHumblePathPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_velocity_plannerBase::onSubPathWithLaneIdState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_planning_msgs::msg::PathWithLaneId is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_planning_msgs::msg::PathWithLaneId consumer due service stopped");
        m_sub_path_with_lane_idConsumer->start();
    }
}


//It will be called when the message of the service is received
void Behavior_velocity_plannerBase::onSubPathWithLaneIdEvent(const core::ContextInfo&, const ACRT::autoware_auto_planning_msgs::msg::PathWithLaneId*)
{
    // Sub Class Behavior_velocity_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_velocity_plannerBase::initSubPathWithLaneId()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("PathWithLaneIdPub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_path_with_lane_idConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_path_with_lane_idConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubPathWithLaneIdState, *this));
        m_sub_path_with_lane_idConsumer->registerHandler<ACRT::autoware_auto_planning_msgs::msg::PathWithLaneId>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubPathWithLaneIdEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_velocity_plannerBase::onSubLaneletMapState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_mapping_msgs::msg::HADMapBin is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_mapping_msgs::msg::HADMapBin consumer due service stopped");
        m_sub_lanelet_mapConsumer->start();
    }
}


//It will be called when the message of the service is received
void Behavior_velocity_plannerBase::onSubLaneletMapEvent(const core::ContextInfo&, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin*)
{
    // Sub Class Behavior_velocity_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_velocity_plannerBase::initSubLaneletMap()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("vector_map_pub_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_lanelet_mapConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_lanelet_mapConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubLaneletMapState, *this));
        m_sub_lanelet_mapConsumer->registerHandler<ACRT::autoware_auto_mapping_msgs::msg::HADMapBin>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubLaneletMapEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_velocity_plannerBase::onSubVirtualTrafficLightStatesState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::tier4_v2x_msgs::msg::VirtualTrafficLightStateArray is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::tier4_v2x_msgs::msg::VirtualTrafficLightStateArray consumer due service stopped");
        m_sub_virtual_traffic_light_statesConsumer->start();
    }
}


//It will be called when the message of the service is received
void Behavior_velocity_plannerBase::onSubVirtualTrafficLightStatesEvent(const core::ContextInfo&, const ACRT::tier4_v2x_msgs::msg::VirtualTrafficLightStateArray*)
{
    // Sub Class Behavior_velocity_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_velocity_plannerBase::initSubVirtualTrafficLightStates()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("fms_control_pub_state_array_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_virtual_traffic_light_statesConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_virtual_traffic_light_statesConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubVirtualTrafficLightStatesState, *this));
        m_sub_virtual_traffic_light_statesConsumer->registerHandler<ACRT::tier4_v2x_msgs::msg::VirtualTrafficLightStateArray>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubVirtualTrafficLightStatesEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_velocity_plannerBase::onPubClearVelLimitState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Behavior_velocity_plannerBase::initPubClearVelLimit()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pub_clear_vel_limit",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_pub_clear_vel_limitProvider->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pub_clear_vel_limitProvider->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onPubClearVelLimitState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service(ACRT::tier4_system_msgs::srv::OperateMrmCallee) is changed
void Behavior_velocity_plannerBase::onMrmServiceOperationState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:MethodCallee ACRT::tier4_system_msgs::srv::OperateMrm is called with state = %d.", static_cast<int>(state));
}


//It will be called when the caller calls this method(ACRT::tier4_system_msgs::srv::OperateMrmCallee)
void Behavior_velocity_plannerBase::onCallMethodMrmServiceOperation(const core::ContextInfo&, acfw::cm::Id callRef, const ACRT::tier4_system_msgs::srv::OperateMrmParams* param)
{
    // Sub Class Behavior_velocity_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_velocity_plannerBase::initMrmServiceOperation()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("mrm_service_operation",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("callee spec is %s.", spec);
    auto res = m_mrm_service_operationCallee->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_mrm_service_operationCallee->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onMrmServiceOperationState, *this));
        m_mrm_service_operationCallee->registerHandler<ACRT::tier4_system_msgs::srv::OperateMrmParams>(utils::FunctionBuilder(&Behavior_velocity_plannerBase::onCallMethodMrmServiceOperation, *this));
    }
    else
    {
        ErrorLog("Fails to create method callee service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_velocity_plannerBase::onSubRouteState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_planning_msgs::msg::LaneletRoute is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_planning_msgs::msg::LaneletRoute consumer due service stopped");
        m_sub_routeConsumer->start();
    }
}


//It will be called when the message of the service is received
void Behavior_velocity_plannerBase::onSubRouteEvent(const core::ContextInfo&, const ACRT::autoware_planning_msgs::msg::LaneletRoute*)
{
    // Sub Class Behavior_velocity_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_velocity_plannerBase::initSubRoute()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("RoutePub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_routeConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_routeConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubRouteState, *this));
        m_sub_routeConsumer->registerHandler<ACRT::autoware_planning_msgs::msg::LaneletRoute>(
            utils::FunctionBuilder(&Behavior_velocity_plannerBase::onSubRouteEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}




}
}
