#include "freespace_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Freespace_planner::onSubGoal1State(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onSubGoal1State(ctx, state);
}


//It will be called when the message of the service is received
void Freespace_planner::onSubGoal1Event(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped* event)
{
    //TODO: you need to process this message
    std::cout << "onSubGoal1Event" << std::endl;
    std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> sub_msg_ 
        = std::make_shared<AC_ROS::geometry_msgs::msg::PoseStamped>();
    sub_msg_->header = event->header;
    sub_msg_->pose = event->pose;
    on_goal1(sub_msg_);
}


//It will be called when the body context is initialized
bool Freespace_planner::initSubGoal1()
{
    return Freespace_plannerBase::initSubGoal1();
}


//It will be called when the state of the service is changed
void Freespace_planner::onSubGoal2State(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onSubGoal2State(ctx, state);
}


//It will be called when the message of the service is received
void Freespace_planner::onSubGoal2Event(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped* event)
{
    //TODO: you need to process this message
    std::cout << "onSubGoal2Event" << std::endl;
    std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> sub_msg_ 
        = std::make_shared<AC_ROS::geometry_msgs::msg::PoseStamped>();
    sub_msg_->header = event->header;
    sub_msg_->pose = event->pose;
    on_goal2(sub_msg_);
}


//It will be called when the body context is initialized
bool Freespace_planner::initSubGoal2()
{
    return Freespace_plannerBase::initSubGoal2();
}


//It will be called when the state of the service is changed
void Freespace_planner::onSubCuspPointState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onSubCuspPointState(ctx, state);
}


//It will be called when the message of the service is received
void Freespace_planner::onSubCuspPointEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped* event)
{
    //TODO: you need to process this message
    // std::cout << "onSubCuspPointEvent" << std::endl;
    cusp_point_ptr_ = std::make_shared<PoseStamped>();
    cusp_point_ptr_->header = event->header;
    cusp_point_ptr_->pose = event->pose;
}


//It will be called when the body context is initialized
bool Freespace_planner::initSubCuspPoint()
{
    return Freespace_plannerBase::initSubCuspPoint();
}


//It will be called when the state of the service is changed
void Freespace_planner::onGoalPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onGoalPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Freespace_planner::initGoalPub()
{
    auto ret = Freespace_plannerBase::initGoalPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::geometry_msgs::msg::PoseStamped::allocate(&m_goal_pub_Provider);
    m_goal_pub_Provider.sendEvent(event);
    ACRT::geometry_msgs::msg::PoseStamped::free(event, &m_goal_pub_Provider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Freespace_planner::onStopPointPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onStopPointPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Freespace_planner::initStopPointPub()
{
    auto ret = Freespace_plannerBase::initStopPointPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::geometry_msgs::msg::PoseStamped::allocate(&m_stop_point_pub_Provider);
    m_stop_point_pub_Provider.sendEvent(event);
    ACRT::geometry_msgs::msg::PoseStamped::free(event, &m_stop_point_pub_Provider);
#endif

    return ret;
}




}
}