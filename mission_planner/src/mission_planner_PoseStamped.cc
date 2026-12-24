#include "mission_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace mission_planner
{

//It will be called when the state of the service is changed
void Mission_planner::onPosestampedsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Mission_plannerBase::onPosestampedsubState(ctx, state);
}


//It will be called when the message of the service is received
void Mission_planner::onPosestampedsubEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped* event)
{
    // arrival_checker_ modified_goal subscriber
    if (arrival_checker_.goal_pose_ == nullptr) {
        arrival_checker_.goal_pose_ = std::make_shared<AC_ROS::geometry_msgs::msg::PoseStamped>();
    }
    arrival_checker_.goal_pose_->header = event->header;
    arrival_checker_.goal_pose_->pose = event->pose;
}


//It will be called when the body context is initialized
bool Mission_planner::initPosestampedsub()
{
    return Mission_plannerBase::initPosestampedsub();
}


//It will be called when the state of the service is changed
void Mission_planner::onPosestampedgoal2subState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Mission_plannerBase::onPosestampedgoal2subState(ctx, state);
}


//It will be called when the message of the service is received
void Mission_planner::onPosestampedgoal2subEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped* event)
{
    // arrival_checker_ goal2 subcriber
    if (arrival_checker_.goal_pose_ == nullptr) {
        arrival_checker_.goal_pose_ = std::make_shared<AC_ROS::geometry_msgs::msg::PoseStamped>();
    }
    arrival_checker_.goal_pose_->header = event->header;
    arrival_checker_.goal_pose_->pose = event->pose;
    
    // mission_planner goal2 subcriber
    const auto goal_sub_ = std::make_shared<AC_ROS::geometry_msgs::msg::PoseStamped>();
    goal_sub_->header = event->header;
    goal_sub_->pose = event->pose;
    on_goal2(goal_sub_);
}


//It will be called when the body context is initialized
bool Mission_planner::initPosestampedgoal2sub()
{
    return Mission_plannerBase::initPosestampedgoal2sub();
}


//It will be called when the state of the service is changed
void Mission_planner::onPosestampedstoppointsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Mission_plannerBase::onPosestampedstoppointsubState(ctx, state);
}


//It will be called when the message of the service is received
void Mission_planner::onPosestampedstoppointsubEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped* event)
{
    //TODO: you need to process this message
    if (arrival_checker_.stop_point_pose_ == nullptr) {
        arrival_checker_.stop_point_pose_ = std::make_shared<AC_ROS::geometry_msgs::msg::PoseStamped>();
    }
    arrival_checker_.stop_point_pose_->header = event->header;
    arrival_checker_.stop_point_pose_->pose = event->pose;
}


//It will be called when the body context is initialized
bool Mission_planner::initPosestampedstoppointsub()
{
    return Mission_plannerBase::initPosestampedstoppointsub();
}


//It will be called when the state of the service is changed
void Mission_planner::onGoal1finepubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Mission_plannerBase::onGoal1finepubState(ctx, state);
}


//It will be called when the body context is initialized
bool Mission_planner::initGoal1finepub()
{
    auto ret = Mission_plannerBase::initGoal1finepub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::geometry_msgs::msg::PoseStamped::allocate(&m_goal1FinePubProvider);
    m_goal1FinePubProvider.sendEvent(event);
    ACRT::geometry_msgs::msg::PoseStamped::free(event, &m_goal1FinePubProvider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Mission_planner::onGoal2finepubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Mission_plannerBase::onGoal2finepubState(ctx, state);
}


//It will be called when the body context is initialized
bool Mission_planner::initGoal2finepub()
{
    auto ret = Mission_plannerBase::initGoal2finepub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::geometry_msgs::msg::PoseStamped::allocate(&m_goal2FinePubProvider);
    m_goal2FinePubProvider.sendEvent(event);
    ACRT::geometry_msgs::msg::PoseStamped::free(event, &m_goal2FinePubProvider);
#endif

    return ret;
}

//It will be called when the state of the service is changed
void Mission_planner::onPosestampedgoal1subState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Mission_plannerBase::onPosestampedgoal1subState(ctx, state);
}


//It will be called when the message of the service is received
void Mission_planner::onPosestampedgoal1subEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped* event)
{
    //TODO: you need to process this message
    const auto goal1_sub_ = std::make_shared<AC_ROS::geometry_msgs::msg::PoseStamped>();
    goal1_sub_->header = event->header;
    goal1_sub_->pose = event->pose;
    on_goal1(goal1_sub_);
}


//It will be called when the body context is initialized
bool Mission_planner::initPosestampedgoal1sub()
{
    return Mission_plannerBase::initPosestampedgoal1sub();
}


}
}
