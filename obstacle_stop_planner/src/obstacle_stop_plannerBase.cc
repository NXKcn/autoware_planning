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
#include "obstacle_stop_plannerBase.h"


#include "std_msgs_ros2_event.h"
        
#include "geometry_msgs_ros2_event.h"
        
#include "nav_msgs_ros2_event.h"
        
#include "tier4_planning_msgs_ros2_event.h"
        
#include "autoware_auto_perception_msgs_ros2_event.h"
        
#include "sensor_msgs_ros2_event.h"
        
#include "kq_msgs_ros2_event.h"
        
#include "autoware_auto_planning_msgs_ros2_event.h"
        
#include "diagnostic_msgs_ros2_event.h"
        




namespace wch_design
{
namespace planning
{

Obstacle_stop_plannerBase::~Obstacle_stop_plannerBase() noexcept = default;
Obstacle_stop_plannerBase::Obstacle_stop_plannerBase(RunnableId runnableId, std::string runnableConfig)
  : Runnable(runnableId, runnableConfig)
{
    m_dropping_bucket_state_subConsumer = std::make_unique<comm::SOAService<ACRT::std_msgs::msg::UInt8Consumer>>();
    m_modified_goal_subConsumer = std::make_unique<comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedConsumer>>();
    m_acceleration_subConsumer = std::make_unique<comm::SOAService<ACRT::geometry_msgs::msg::AccelWithCovarianceStampedConsumer>>();
    m_kinematic_state_subConsumer = std::make_unique<comm::SOAService<ACRT::nav_msgs::msg::OdometryConsumer>>();
    m_expand_stop_range_subConsumer = std::make_unique<comm::SOAService<ACRT::tier4_planning_msgs::msg::ExpandStopRangeConsumer>>();
    m_objects_subConsumer = std::make_unique<comm::SOAService<ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer>>();
    m_pointcloud_subConsumer = std::make_unique<comm::SOAService<ACRT::sensor_msgs::msg::PointCloud2Consumer>>();
    m_stop_point_subConsumer = std::make_unique<comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedConsumer>>();
    m_planning2control_subConsumer = std::make_unique<comm::SOAService<ACRT::kq_msgs::msg::GoalReachedConsumer>>();
    m_priority_subConsumer = std::make_unique<comm::SOAService<ACRT::std_msgs::msg::Int8Consumer>>();
    m_goal2_subConsumer = std::make_unique<comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedConsumer>>();
    m_max_velocity_subConsumer = std::make_unique<comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer>>();
    m_trajectory_subConsumer = std::make_unique<comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer>>();
    m_aeb_Information_pubProvider = std::make_unique<comm::SOAService<ACRT::kq_msgs::msg::AebInformationProvider>>();
    m_is_arrived_fixedpointarrived_pubProvider = std::make_unique<comm::SOAService<ACRT::std_msgs::msg::BoolProvider>>();
    m_clear_velocity_limit_pubProvider = std::make_unique<comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider>>();
    m_trajectory_pubProvider = std::make_unique<comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider>>();
    m_max_velocity_candidates_pubProvider = std::make_unique<comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitProvider>>();
    m_stop_reason_pubProvider = std::make_unique<comm::SOAService<ACRT::diagnostic_msgs::msg::DiagnosticStatusProvider>>();
    m_planning_state_subConsumer = std::make_unique<comm::SOAService<ACRT::std_msgs::msg::BoolConsumer>>();
    m_stop_object_pubProvider = std::make_unique<comm::SOAService<ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsProvider>>();
    m_stop_point_pubProvider = std::make_unique<comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedProvider>>();
    m_pose_in_map_subConsumer = std::make_unique<comm::SOAService<ACRT::kq_msgs::msg::PoseInMapConsumer>>();

}
//Initialize the runnable instance when it starts
bool Obstacle_stop_plannerBase::init() noexcept
{


    //Initialize the service(ACRT::std_msgs::msg::UInt8Consumer)
    if (!initDroppingBucketStateSub())
    {
        ErrorLog("failed to init ACRT::std_msgs::msg::UInt8Consumer");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (!initModifiedGoalSub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::AccelWithCovarianceStampedConsumer)
    if (!initAccelerationSub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::AccelWithCovarianceStampedConsumer");
        return false;
    }
    //Initialize the service(ACRT::nav_msgs::msg::OdometryConsumer)
    if (!initKinematicStateSub())
    {
        ErrorLog("failed to init ACRT::nav_msgs::msg::OdometryConsumer");
        return false;
    }
    //Initialize the service(ACRT::tier4_planning_msgs::msg::ExpandStopRangeConsumer)
    if (!initExpandStopRangeSub())
    {
        ErrorLog("failed to init ACRT::tier4_planning_msgs::msg::ExpandStopRangeConsumer");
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
    //Initialize the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (!initStopPointSub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Initialize the service(ACRT::kq_msgs::msg::GoalReachedConsumer)
    if (!initPlanning2controlSub())
    {
        ErrorLog("failed to init ACRT::kq_msgs::msg::GoalReachedConsumer");
        return false;
    }
    //Initialize the service(ACRT::std_msgs::msg::Int8Consumer)
    if (!initPrioritySub())
    {
        ErrorLog("failed to init ACRT::std_msgs::msg::Int8Consumer");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (!initGoal2Sub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Initialize the service(ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer)
    if (!initMaxVelocitySub())
    {
        ErrorLog("failed to init ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer)
    if (!initTrajectorySub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer");
        return false;
    }
    //Initialize the service(ACRT::kq_msgs::msg::AebInformationProvider)
    if (!initAebInformationPub())
    {
        ErrorLog("failed to init ACRT::kq_msgs::msg::AebInformationProvider");
        return false;
    }
    //Initialize the service(ACRT::std_msgs::msg::BoolProvider)
    if (!initIsArrivedFixedpointarrivedPub())
    {
        ErrorLog("failed to init ACRT::std_msgs::msg::BoolProvider");
        return false;
    }
    //Initialize the service(ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider)
    if (!initClearVelocityLimitPub())
    {
        ErrorLog("failed to init ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (!initTrajectoryPub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Initialize the service(ACRT::tier4_planning_msgs::msg::VelocityLimitProvider)
    if (!initMaxVelocityCandidatesPub())
    {
        ErrorLog("failed to init ACRT::tier4_planning_msgs::msg::VelocityLimitProvider");
        return false;
    }
    //Initialize the service(ACRT::diagnostic_msgs::msg::DiagnosticStatusProvider)
    if (!initStopReasonPub())
    {
        ErrorLog("failed to init ACRT::diagnostic_msgs::msg::DiagnosticStatusProvider");
        return false;
    }
    //Initialize the service(ACRT::std_msgs::msg::BoolConsumer)
    // v1.6.3: 删除planning state 相关内容
    // if (!initPlanningStateSub())
    // {
    //     ErrorLog("failed to init ACRT::std_msgs::msg::BoolConsumer");
    //     return false;
    // }
    //Initialize the service(ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsProvider)
    if (!initStopObjectPub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsProvider");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseStampedProvider)
    if (!initStopPointPub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseStampedProvider");
        return false;
    }
    //Initialize the service(ACRT::kq_msgs::msg::PoseInMapConsumer)
    if (!initPoseInMapSub())
    {
        ErrorLog("failed to init ACRT::kq_msgs::msg::PoseInMapConsumer");
        return false;
    }

    //Start the service(ACRT::std_msgs::msg::UInt8Consumer)
    if (acfw::cm::Result::OK != m_dropping_bucket_state_subConsumer->start())
    {
        ErrorLog("failed to start ACRT::std_msgs::msg::UInt8Consumer");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (acfw::cm::Result::OK != m_modified_goal_subConsumer->start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::AccelWithCovarianceStampedConsumer)
    if (acfw::cm::Result::OK != m_acceleration_subConsumer->start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::AccelWithCovarianceStampedConsumer");
        return false;
    }
    //Start the service(ACRT::nav_msgs::msg::OdometryConsumer)
    if (acfw::cm::Result::OK != m_kinematic_state_subConsumer->start())
    {
        ErrorLog("failed to start ACRT::nav_msgs::msg::OdometryConsumer");
        return false;
    }
    //Start the service(ACRT::tier4_planning_msgs::msg::ExpandStopRangeConsumer)
    if (acfw::cm::Result::OK != m_expand_stop_range_subConsumer->start())
    {
        ErrorLog("failed to start ACRT::tier4_planning_msgs::msg::ExpandStopRangeConsumer");
        return false;
    }
    //Start the service(ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer)
    if (acfw::cm::Result::OK != m_objects_subConsumer->start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer");
        return false;
    }
    //Start the service(ACRT::sensor_msgs::msg::PointCloud2Consumer)
    if (acfw::cm::Result::OK != m_pointcloud_subConsumer->start())
    {
        ErrorLog("failed to start ACRT::sensor_msgs::msg::PointCloud2Consumer");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (acfw::cm::Result::OK != m_stop_point_subConsumer->start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Start the service(ACRT::kq_msgs::msg::GoalReachedConsumer)
    if (acfw::cm::Result::OK != m_planning2control_subConsumer->start())
    {
        ErrorLog("failed to start ACRT::kq_msgs::msg::GoalReachedConsumer");
        return false;
    }
    //Start the service(ACRT::std_msgs::msg::Int8Consumer)
    if (acfw::cm::Result::OK != m_priority_subConsumer->start())
    {
        ErrorLog("failed to start ACRT::std_msgs::msg::Int8Consumer");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (acfw::cm::Result::OK != m_goal2_subConsumer->start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Start the service(ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer)
    if (acfw::cm::Result::OK != m_max_velocity_subConsumer->start())
    {
        ErrorLog("failed to start ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer)
    if (acfw::cm::Result::OK != m_trajectory_subConsumer->start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer");
        return false;
    }
    //Start the service(ACRT::kq_msgs::msg::AebInformationProvider)
    if (acfw::cm::Result::OK != m_aeb_Information_pubProvider->start())
    {
        ErrorLog("failed to start ACRT::kq_msgs::msg::AebInformationProvider");
        return false;
    }
    //Start the service(ACRT::std_msgs::msg::BoolProvider)
    if (acfw::cm::Result::OK != m_is_arrived_fixedpointarrived_pubProvider->start())
    {
        ErrorLog("failed to start ACRT::std_msgs::msg::BoolProvider");
        return false;
    }
    //Start the service(ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider)
    if (acfw::cm::Result::OK != m_clear_velocity_limit_pubProvider->start())
    {
        ErrorLog("failed to start ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_trajectory_pubProvider->start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Start the service(ACRT::tier4_planning_msgs::msg::VelocityLimitProvider)
    if (acfw::cm::Result::OK != m_max_velocity_candidates_pubProvider->start())
    {
        ErrorLog("failed to start ACRT::tier4_planning_msgs::msg::VelocityLimitProvider");
        return false;
    }
    //Start the service(ACRT::diagnostic_msgs::msg::DiagnosticStatusProvider)
    if (acfw::cm::Result::OK != m_stop_reason_pubProvider->start())
    {
        ErrorLog("failed to start ACRT::diagnostic_msgs::msg::DiagnosticStatusProvider");
        return false;
    }
    //Start the service(ACRT::std_msgs::msg::BoolConsumer)
    // if (acfw::cm::Result::OK != m_planning_state_subConsumer->start())
    // {
    //     ErrorLog("failed to start ACRT::std_msgs::msg::BoolConsumer");
    //     return false;
    // }
    //Start the service(ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsProvider)
    if (acfw::cm::Result::OK != m_stop_object_pubProvider->start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsProvider");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseStampedProvider)
    if (acfw::cm::Result::OK != m_stop_point_pubProvider->start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseStampedProvider");
        return false;
    }
    //Start the service(ACRT::kq_msgs::msg::PoseInMapConsumer)
    if (acfw::cm::Result::OK != m_pose_in_map_subConsumer->start())
    {
        ErrorLog("failed to start ACRT::kq_msgs::msg::PoseInMapConsumer");
        return false;
    }

    return true;
}

//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onDroppingBucketStateSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::std_msgs::msg::UInt8 is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::std_msgs::msg::UInt8 consumer due service stopped");
        m_dropping_bucket_state_subConsumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_stop_plannerBase::onDroppingBucketStateSubEvent(const core::ContextInfo&, const ACRT::std_msgs::msg::UInt8*)
{
    // Sub Class Obstacle_stop_planner should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initDroppingBucketStateSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("dropping_bucket_state_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_dropping_bucket_state_subConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_dropping_bucket_state_subConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onDroppingBucketStateSubState, *this));
        m_dropping_bucket_state_subConsumer->registerHandler<ACRT::std_msgs::msg::UInt8>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onDroppingBucketStateSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onModifiedGoalSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::geometry_msgs::msg::PoseStamped consumer due service stopped");
        m_modified_goal_subConsumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_stop_plannerBase::onModifiedGoalSubEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped*)
{
    // Sub Class Obstacle_stop_planner should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initModifiedGoalSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("modified_goal_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_modified_goal_subConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_modified_goal_subConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onModifiedGoalSubState, *this));
        m_modified_goal_subConsumer->registerHandler<ACRT::geometry_msgs::msg::PoseStamped>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onModifiedGoalSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onAccelerationSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::geometry_msgs::msg::AccelWithCovarianceStamped is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::geometry_msgs::msg::AccelWithCovarianceStamped consumer due service stopped");
        m_acceleration_subConsumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_stop_plannerBase::onAccelerationSubEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::AccelWithCovarianceStamped*)
{
    // Sub Class Obstacle_stop_planner should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initAccelerationSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("acceleration_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_acceleration_subConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_acceleration_subConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onAccelerationSubState, *this));
        m_acceleration_subConsumer->registerHandler<ACRT::geometry_msgs::msg::AccelWithCovarianceStamped>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onAccelerationSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onKinematicStateSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::nav_msgs::msg::Odometry is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::nav_msgs::msg::Odometry consumer due service stopped");
        m_kinematic_state_subConsumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_stop_plannerBase::onKinematicStateSubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry*)
{
    // Sub Class Obstacle_stop_planner should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initKinematicStateSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("kinematic_state_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_kinematic_state_subConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_kinematic_state_subConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onKinematicStateSubState, *this));
        m_kinematic_state_subConsumer->registerHandler<ACRT::nav_msgs::msg::Odometry>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onKinematicStateSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onExpandStopRangeSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::tier4_planning_msgs::msg::ExpandStopRange is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::tier4_planning_msgs::msg::ExpandStopRange consumer due service stopped");
        m_expand_stop_range_subConsumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_stop_plannerBase::onExpandStopRangeSubEvent(const core::ContextInfo&, const ACRT::tier4_planning_msgs::msg::ExpandStopRange*)
{
    // Sub Class Obstacle_stop_planner should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initExpandStopRangeSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("expand_stop_range_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_expand_stop_range_subConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_expand_stop_range_subConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onExpandStopRangeSubState, *this));
        m_expand_stop_range_subConsumer->registerHandler<ACRT::tier4_planning_msgs::msg::ExpandStopRange>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onExpandStopRangeSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onObjectsSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_perception_msgs::msg::PredictedObjects is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_perception_msgs::msg::PredictedObjects consumer due service stopped");
        m_objects_subConsumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_stop_plannerBase::onObjectsSubEvent(const core::ContextInfo&, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects*)
{
    // Sub Class Obstacle_stop_planner should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initObjectsSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("objects_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_objects_subConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_objects_subConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onObjectsSubState, *this));
        m_objects_subConsumer->registerHandler<ACRT::autoware_auto_perception_msgs::msg::PredictedObjects>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onObjectsSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onPointcloudSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::sensor_msgs::msg::PointCloud2 is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::sensor_msgs::msg::PointCloud2 consumer due service stopped");
        m_pointcloud_subConsumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_stop_plannerBase::onPointcloudSubEvent(const core::ContextInfo&, const ACRT::sensor_msgs::msg::PointCloud2*)
{
    // Sub Class Obstacle_stop_planner should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initPointcloudSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pointcloud_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_pointcloud_subConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pointcloud_subConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onPointcloudSubState, *this));
        m_pointcloud_subConsumer->registerHandler<ACRT::sensor_msgs::msg::PointCloud2>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onPointcloudSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onStopPointSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::geometry_msgs::msg::PoseStamped consumer due service stopped");
        m_stop_point_subConsumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_stop_plannerBase::onStopPointSubEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped*)
{
    // Sub Class Obstacle_stop_planner should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initStopPointSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("stop_point_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_stop_point_subConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_stop_point_subConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onStopPointSubState, *this));
        m_stop_point_subConsumer->registerHandler<ACRT::geometry_msgs::msg::PoseStamped>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onStopPointSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onPlanning2controlSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::kq_msgs::msg::GoalReached is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::kq_msgs::msg::GoalReached consumer due service stopped");
        m_planning2control_subConsumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_stop_plannerBase::onPlanning2controlSubEvent(const core::ContextInfo&, const ACRT::kq_msgs::msg::GoalReached*)
{
    // Sub Class Obstacle_stop_planner should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initPlanning2controlSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("planning2control_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_planning2control_subConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_planning2control_subConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onPlanning2controlSubState, *this));
        m_planning2control_subConsumer->registerHandler<ACRT::kq_msgs::msg::GoalReached>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onPlanning2controlSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onPrioritySubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::std_msgs::msg::Int8 is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::std_msgs::msg::Int8 consumer due service stopped");
        m_priority_subConsumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_stop_plannerBase::onPrioritySubEvent(const core::ContextInfo&, const ACRT::std_msgs::msg::Int8*)
{
    // Sub Class Obstacle_stop_planner should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initPrioritySub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("priority_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_priority_subConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_priority_subConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onPrioritySubState, *this));
        m_priority_subConsumer->registerHandler<ACRT::std_msgs::msg::Int8>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onPrioritySubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onGoal2SubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::geometry_msgs::msg::PoseStamped consumer due service stopped");
        m_goal2_subConsumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_stop_plannerBase::onGoal2SubEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped*)
{
    // Sub Class Obstacle_stop_planner should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initGoal2Sub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("goal2_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_goal2_subConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_goal2_subConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onGoal2SubState, *this));
        m_goal2_subConsumer->registerHandler<ACRT::geometry_msgs::msg::PoseStamped>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onGoal2SubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onMaxVelocitySubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::tier4_planning_msgs::msg::VelocityLimit is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::tier4_planning_msgs::msg::VelocityLimit consumer due service stopped");
        m_max_velocity_subConsumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_stop_plannerBase::onMaxVelocitySubEvent(const core::ContextInfo&, const ACRT::tier4_planning_msgs::msg::VelocityLimit*)
{
    // Sub Class Obstacle_stop_planner should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initMaxVelocitySub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("max_velocity_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_max_velocity_subConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_max_velocity_subConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onMaxVelocitySubState, *this));
        m_max_velocity_subConsumer->registerHandler<ACRT::tier4_planning_msgs::msg::VelocityLimit>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onMaxVelocitySubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onTrajectorySubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_planning_msgs::msg::Trajectory consumer due service stopped");
        m_trajectory_subConsumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_stop_plannerBase::onTrajectorySubEvent(const core::ContextInfo&, const ACRT::autoware_auto_planning_msgs::msg::Trajectory*)
{
    // Sub Class Obstacle_stop_planner should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initTrajectorySub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("trajectory_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_trajectory_subConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_trajectory_subConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onTrajectorySubState, *this));
        m_trajectory_subConsumer->registerHandler<ACRT::autoware_auto_planning_msgs::msg::Trajectory>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onTrajectorySubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onAebInformationPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::kq_msgs::msg::AebInformation is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initAebInformationPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("Aeb_Information_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_aeb_Information_pubProvider->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_aeb_Information_pubProvider->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onAebInformationPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onIsArrivedFixedpointarrivedPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::std_msgs::msg::Bool is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initIsArrivedFixedpointarrivedPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("is_arrived_fixedpointarrived_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_is_arrived_fixedpointarrived_pubProvider->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_is_arrived_fixedpointarrived_pubProvider->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onIsArrivedFixedpointarrivedPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onClearVelocityLimitPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initClearVelocityLimitPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("clear_velocity_limit_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_clear_velocity_limit_pubProvider->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_clear_velocity_limit_pubProvider->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onClearVelocityLimitPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onTrajectoryPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initTrajectoryPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("trajectory_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_trajectory_pubProvider->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_trajectory_pubProvider->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onTrajectoryPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onMaxVelocityCandidatesPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::tier4_planning_msgs::msg::VelocityLimit is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initMaxVelocityCandidatesPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("max_velocity_candidates_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_max_velocity_candidates_pubProvider->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_max_velocity_candidates_pubProvider->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onMaxVelocityCandidatesPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onStopReasonPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::diagnostic_msgs::msg::DiagnosticStatus is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initStopReasonPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("stop_reason_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_stop_reason_pubProvider->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_stop_reason_pubProvider->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onStopReasonPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onPlanningStateSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::std_msgs::msg::Bool is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::std_msgs::msg::Bool consumer due service stopped");
        m_planning_state_subConsumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_stop_plannerBase::onPlanningStateSubEvent(const core::ContextInfo&, const ACRT::std_msgs::msg::Bool*)
{
    // Sub Class Obstacle_stop_planner should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initPlanningStateSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("planning_state_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_planning_state_subConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_planning_state_subConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onPlanningStateSubState, *this));
        m_planning_state_subConsumer->registerHandler<ACRT::std_msgs::msg::Bool>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onPlanningStateSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onStopObjectPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_perception_msgs::msg::PredictedObjects is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initStopObjectPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("stop_object_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_stop_object_pubProvider->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_stop_object_pubProvider->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onStopObjectPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onStopPointPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initStopPointPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("stop_point_pub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_stop_point_pubProvider->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_stop_point_pubProvider->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onStopPointPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Obstacle_stop_plannerBase::onPoseInMapSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::kq_msgs::msg::PoseInMap is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::kq_msgs::msg::PoseInMap consumer due service stopped");
        m_pose_in_map_subConsumer->start();
    }
}


//It will be called when the message of the service is received
void Obstacle_stop_plannerBase::onPoseInMapSubEvent(const core::ContextInfo&, const ACRT::kq_msgs::msg::PoseInMap*)
{
    // Sub Class Obstacle_stop_planner should override it by need
}


//It will be called when the body context is initialized
bool Obstacle_stop_plannerBase::initPoseInMapSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pose_in_map_sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_pose_in_map_subConsumer->create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pose_in_map_subConsumer->registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onPoseInMapSubState, *this));
        m_pose_in_map_subConsumer->registerHandler<ACRT::kq_msgs::msg::PoseInMap>(
            utils::FunctionBuilder(&Obstacle_stop_plannerBase::onPoseInMapSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}




}
}