#include "obstacle_stop_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

namespace motion_planning
{

//It will be called when the state of the service is changed
void Obstacle_stop_planner::onModifiedGoalSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onModifiedGoalSubState(ctx, state);
}


//It will be called when the message of the service is received
void Obstacle_stop_planner::onModifiedGoalSubEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped* event)
{
    AC_ROS::geometry_msgs::msg::PoseStamped tmp;
    tmp.header = event->header;
    tmp.pose = event->pose;
    arrival_checker_->goal_pose_ = std::make_shared<AC_ROS::geometry_msgs::msg::PoseStamped>(tmp);
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initModifiedGoalSub()
{
    return Obstacle_stop_plannerBase::initModifiedGoalSub();
}


//It will be called when the state of the service is changed
void Obstacle_stop_planner::onStopPointSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onStopPointSubState(ctx, state);
}


//It will be called when the message of the service is received
void Obstacle_stop_planner::onStopPointSubEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped* event)
{
    AC_ROS::geometry_msgs::msg::PoseStamped tmp;
    tmp.header = event->header;
    tmp.pose = event->pose;
    arrival_checker_->stop_point_pose_ = std::make_shared<AC_ROS::geometry_msgs::msg::PoseStamped>(tmp);
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initStopPointSub()
{
    return Obstacle_stop_plannerBase::initStopPointSub();
}


//It will be called when the state of the service is changed
void Obstacle_stop_planner::onGoal2SubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onGoal2SubState(ctx, state);
}


//It will be called when the message of the service is received
void Obstacle_stop_planner::onGoal2SubEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped* event)
{
    AC_ROS::geometry_msgs::msg::PoseStamped tmp;
    tmp.header = event->header;
    tmp.pose = event->pose;
    arrival_checker_->goal_pose_ = std::make_shared<AC_ROS::geometry_msgs::msg::PoseStamped>(tmp);
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initGoal2Sub()
{
    return Obstacle_stop_plannerBase::initGoal2Sub();
}


//It will be called when the state of the service is changed
void Obstacle_stop_planner::onStopPointPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onStopPointPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initStopPointPub()
{
    auto ret = Obstacle_stop_plannerBase::initStopPointPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::geometry_msgs::msg::PoseStamped::allocate(m_stop_point_pubProvider.get());
    m_stop_point_pubProvider->sendEvent(event);
    ACRT::geometry_msgs::msg::PoseStamped::free(event, m_stop_point_pubProvider.get());
#endif

    return ret;
}



}
