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
#include "obstacle_velocity_limiterBase.h"

#include "autoware_auto_planning_msgs_ros2_event.h"
#include "nav_msgs_ros2_event.h"
#include "sensor_msgs_ros2_event.h"
#include "autoware_auto_perception_msgs_ros2_event.h"
#include "autoware_auto_mapping_msgs_ros2_event.h"
#include "autoware_auto_planning_msgs_ros2_event.h"
#include "visualization_msgs_ros2_event.h"
#include "std_msgs_ros2_event.h"
#include "nav_msgs_ros2_event.h"
#include "tier4_planning_msgs_ros2_event.h"
#include "tier4_v2x_msgs_ros2_event.h"




namespace wch_design
{
namespace planning
{

Obstacle_velocity_limiterBase::~Obstacle_velocity_limiterBase() noexcept = default;
Obstacle_velocity_limiterBase::Obstacle_velocity_limiterBase(RunnableId runnableId, std::string runnableConfig)
  : Runnable(runnableId, runnableConfig)
{
    m_sub_trajectory_Consumer = std::make_unique<comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer>>();
    m_sub_occupancy_grid_Consumer = std::make_unique<comm::SOAService<ACRT::nav_msgs::msg::OccupancyGridConsumer>>();
    m_sub_pointcloud_Consumer = std::make_unique<comm::SOAService<ACRT::sensor_msgs::msg::PointCloud2Consumer>>();
    m_sub_objects_Consumer = std::make_unique<comm::SOAService<ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer>>();
    m_map_sub_Consumer = std::make_unique<comm::SOAService<ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer>>();
    m_pub_trajectory_Provider = std::make_unique<comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider>>();
    m_pub_debug_markers_Provider = std::make_unique<comm::SOAService<ACRT::visualization_msgs::msg::MarkerArrayProvider>>();
    m_pub_runtime_Provider = std::make_unique<comm::SOAService<ACRT::std_msgs::msg::Int64Provider>>();
    m_sub_odom_Consumer = std::make_unique<comm::SOAService<ACRT::nav_msgs::msg::OdometryConsumer>>();
    m_pub_vel_limit_Provider = std::make_unique<comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitProvider>>();
    m_pub_clear_vel_limit_Provider = std::make_unique<comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider>>();
    m_sub_command_Consumer = std::make_unique<comm::SOAService<ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArrayConsumer>>();

}
//Initialize the runnable instance when it starts
bool Obstacle_velocity_limiterBase::init() noexcept
{


    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer)
    if (!initSubTrajectory())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer");
        return false;
    }
    //Initialize the service(ACRT::nav_msgs::msg::OccupancyGridConsumer)
    if (!initSubOccupancyGrid())
    {
        ErrorLog("failed to init ACRT::nav_msgs::msg::OccupancyGridConsumer");
        return false;
    }
    //Initialize the service(ACRT::sensor_msgs::msg::PointCloud2Consumer)
    if (!initSubPointcloud())
    {
        ErrorLog("failed to init ACRT::sensor_msgs::msg::PointCloud2Consumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer)
    if (!initSubObjects())
    {
        ErrorLog("failed to init ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer)
    if (!initMapSub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (!initPubTrajectory())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Initialize the service(ACRT::visualization_msgs::msg::MarkerArrayProvider)
    if (!initPubDebugMarkers())
    {
        ErrorLog("failed to init ACRT::visualization_msgs::msg::MarkerArrayProvider");
        return false;
    }
    //Initialize the service(ACRT::std_msgs::msg::Int64Provider)
    if (!initPubRuntime())
    {
        ErrorLog("failed to init ACRT::std_msgs::msg::Int64Provider");
        return false;
    }
    //Initialize the service(ACRT::nav_msgs::msg::OdometryConsumer)
    if (!initSubOdom())
    {
        ErrorLog("failed to init ACRT::nav_msgs::msg::OdometryConsumer");
        return false;
    }
    //Initialize the service(ACRT::tier4_planning_msgs::msg::VelocityLimitProvider)
    if (!initPubVelLimit())
    {
        ErrorLog("failed to init ACRT::tier4_planning_msgs::msg::VelocityLimitProvider");
        return false;
    }
    //Initialize the service(ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider)
    if (!initPubClearVelLimit())
    {
        ErrorLog("failed to init ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider");
        return false;
    }
    //Initialize the service(ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArrayConsumer)
    if (!initSubCommand())
    {
        ErrorLog("failed to init ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArrayConsumer");
        return false;
    }

    //Start the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer)
    if (acfw::cm::Result::OK != m_sub_trajectory_Consumer->start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer");
        return false;
    }
    //Start the service(ACRT::nav_msgs::msg::OccupancyGridConsumer)
    if (acfw::cm::Result::OK != m_sub_occupancy_grid_Consumer->start())
    {
        ErrorLog("failed to start ACRT::nav_msgs::msg::OccupancyGridConsumer");
        return false;
    }
    //Start the service(ACRT::sensor_msgs::msg::PointCloud2Consumer)
    if (acfw::cm::Result::OK != m_sub_pointcloud_Consumer->start())
    {
        ErrorLog("failed to start ACRT::sensor_msgs::msg::PointCloud2Consumer");
        return false;
    }
    //Start the service(ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer)
    if (acfw::cm::Result::OK != m_sub_objects_Consumer->start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer");
        return false;
    }
    //Start the service(ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer)
    if (acfw::cm::Result::OK != m_map_sub_Consumer->start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_pub_trajectory_Provider->start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Start the service(ACRT::visualization_msgs::msg::MarkerArrayProvider)
    if (acfw::cm::Result::OK != m_pub_debug_markers_Provider->start())
    {
        ErrorLog("failed to start ACRT::visualization_msgs::msg::MarkerArrayProvider");
        return false;
    }
    //Start the service(ACRT::std_msgs::msg::Int64Provider)
    if (acfw::cm::Result::OK != m_pub_runtime_Provider->start())
    {
        ErrorLog("failed to start ACRT::std_msgs::msg::Int64Provider");
        return false;
    }
    //Start the service(ACRT::nav_msgs::msg::OdometryConsumer)
    if (acfw::cm::Result::OK != m_sub_odom_Consumer->start())
    {
        ErrorLog("failed to start ACRT::nav_msgs::msg::OdometryConsumer");
        return false;
    }
    //Start the service(ACRT::tier4_planning_msgs::msg::VelocityLimitProvider)
    if (acfw::cm::Result::OK != m_pub_vel_limit_Provider->start())
    {
        ErrorLog("failed to start ACRT::tier4_planning_msgs::msg::VelocityLimitProvider");
        return false;
    }
    //Start the service(ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider)
    if (acfw::cm::Result::OK != m_pub_clear_vel_limit_Provider->start())
    {
        ErrorLog("failed to start ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider");
        return false;
    }
    //Start the service(ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArrayConsumer)
    if (acfw::cm::Result::OK != m_sub_command_Consumer->start())
    {
        ErrorLog("failed to start ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArrayConsumer");
        return false;
    }

    return true;
}

//It will be called when the state of the service is changed
void Obstacle_velocity_limiterBase::onSubTrajectoryState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_planning_msgs::msg::Trajectory consumer due service stopped");
        m_sub_trajectory_Consumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_velocity_limiterBase::onSubTrajectoryEvent(const core::ContextInfo&, const ACRT::autoware_auto_planning_msgs::msg::Trajectory*)
{
    // Sub Class Obstacle_velocity_limiter should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_velocity_limiterBase::initSubTrajectory()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_trajectory_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_trajectory_Consumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_trajectory_Consumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_velocity_limiterBase::onSubTrajectoryState, *this));
        m_sub_trajectory_Consumer->registerHandler<ACRT::autoware_auto_planning_msgs::msg::Trajectory>(
            utils::FunctionBuilder(&Obstacle_velocity_limiterBase::onSubTrajectoryEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_velocity_limiterBase::onSubOccupancyGridState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::nav_msgs::msg::OccupancyGrid is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::nav_msgs::msg::OccupancyGrid consumer due service stopped");
        m_sub_occupancy_grid_Consumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_velocity_limiterBase::onSubOccupancyGridEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::OccupancyGrid*)
{
    // Sub Class Obstacle_velocity_limiter should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_velocity_limiterBase::initSubOccupancyGrid()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_occupancy_grid_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_occupancy_grid_Consumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_occupancy_grid_Consumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_velocity_limiterBase::onSubOccupancyGridState, *this));
        m_sub_occupancy_grid_Consumer->registerHandler<ACRT::nav_msgs::msg::OccupancyGrid>(
            utils::FunctionBuilder(&Obstacle_velocity_limiterBase::onSubOccupancyGridEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_velocity_limiterBase::onSubPointcloudState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::sensor_msgs::msg::PointCloud2 is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::sensor_msgs::msg::PointCloud2 consumer due service stopped");
        m_sub_pointcloud_Consumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_velocity_limiterBase::onSubPointcloudEvent(const core::ContextInfo&, const ACRT::sensor_msgs::msg::PointCloud2*)
{
    // Sub Class Obstacle_velocity_limiter should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_velocity_limiterBase::initSubPointcloud()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_pointcloud_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_pointcloud_Consumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_pointcloud_Consumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_velocity_limiterBase::onSubPointcloudState, *this));
        m_sub_pointcloud_Consumer->registerHandler<ACRT::sensor_msgs::msg::PointCloud2>(
            utils::FunctionBuilder(&Obstacle_velocity_limiterBase::onSubPointcloudEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_velocity_limiterBase::onSubObjectsState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_perception_msgs::msg::PredictedObjects is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_perception_msgs::msg::PredictedObjects consumer due service stopped");
        m_sub_objects_Consumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_velocity_limiterBase::onSubObjectsEvent(const core::ContextInfo&, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects*)
{
    // Sub Class Obstacle_velocity_limiter should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_velocity_limiterBase::initSubObjects()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_objects_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_objects_Consumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_objects_Consumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_velocity_limiterBase::onSubObjectsState, *this));
        m_sub_objects_Consumer->registerHandler<ACRT::autoware_auto_perception_msgs::msg::PredictedObjects>(
            utils::FunctionBuilder(&Obstacle_velocity_limiterBase::onSubObjectsEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_velocity_limiterBase::onMapSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_mapping_msgs::msg::HADMapBin is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_mapping_msgs::msg::HADMapBin consumer due service stopped");
        m_map_sub_Consumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_velocity_limiterBase::onMapSubEvent(const core::ContextInfo&, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin*)
{
    // Sub Class Obstacle_velocity_limiter should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_velocity_limiterBase::initMapSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("map_sub_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_map_sub_Consumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_map_sub_Consumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_velocity_limiterBase::onMapSubState, *this));
        m_map_sub_Consumer->registerHandler<ACRT::autoware_auto_mapping_msgs::msg::HADMapBin>(
            utils::FunctionBuilder(&Obstacle_velocity_limiterBase::onMapSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_velocity_limiterBase::onPubTrajectoryState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_velocity_limiterBase::initPubTrajectory()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pub_trajectory_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_pub_trajectory_Provider->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pub_trajectory_Provider->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_velocity_limiterBase::onPubTrajectoryState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_velocity_limiterBase::onPubDebugMarkersState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::visualization_msgs::msg::MarkerArray is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_velocity_limiterBase::initPubDebugMarkers()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pub_debug_markers_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_pub_debug_markers_Provider->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pub_debug_markers_Provider->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_velocity_limiterBase::onPubDebugMarkersState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_velocity_limiterBase::onPubRuntimeState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::std_msgs::msg::Int64 is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_velocity_limiterBase::initPubRuntime()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pub_runtime_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_pub_runtime_Provider->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pub_runtime_Provider->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_velocity_limiterBase::onPubRuntimeState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_velocity_limiterBase::onSubOdomState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::nav_msgs::msg::Odometry is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::nav_msgs::msg::Odometry consumer due service stopped");
        m_sub_odom_Consumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_velocity_limiterBase::onSubOdomEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry*)
{
    // Sub Class Obstacle_velocity_limiter should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_velocity_limiterBase::initSubOdom()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_odom_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_odom_Consumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_odom_Consumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_velocity_limiterBase::onSubOdomState, *this));
        m_sub_odom_Consumer->registerHandler<ACRT::nav_msgs::msg::Odometry>(
            utils::FunctionBuilder(&Obstacle_velocity_limiterBase::onSubOdomEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_velocity_limiterBase::onPubVelLimitState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::tier4_planning_msgs::msg::VelocityLimit is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_velocity_limiterBase::initPubVelLimit()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pub_vel_limit_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_pub_vel_limit_Provider->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pub_vel_limit_Provider->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_velocity_limiterBase::onPubVelLimitState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_velocity_limiterBase::onPubClearVelLimitState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_velocity_limiterBase::initPubClearVelLimit()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pub_clear_vel_limit_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_pub_clear_vel_limit_Provider->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pub_clear_vel_limit_Provider->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_velocity_limiterBase::onPubClearVelLimitState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_velocity_limiterBase::onSubCommandState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArray is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArray consumer due service stopped");
        m_sub_command_Consumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_velocity_limiterBase::onSubCommandEvent(const core::ContextInfo&, const ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArray*)
{
    // Sub Class Obstacle_velocity_limiter should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_velocity_limiterBase::initSubCommand()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_command_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_command_Consumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_command_Consumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_velocity_limiterBase::onSubCommandState, *this));
        m_sub_command_Consumer->registerHandler<ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArray>(
            utils::FunctionBuilder(&Obstacle_velocity_limiterBase::onSubCommandEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}




}
}
