#include "scenario_selector.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace scenario_selector
{

//It will be called when the state of the service is changed
void Scenario_selector::onGoal1subState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Scenario_selectorBase::onGoal1subState(ctx, state);
}


//It will be called when the message of the service is received
void Scenario_selector::onGoal1subEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped* event)
{
    //TODO: you need to process this message
    goal1_pose_ = std::make_shared<AC_ROS::geometry_msgs::msg::PoseStamped>();
    goal1_pose_->header = event->header;
    goal1_pose_->pose = event->pose;
    recv_new_goal1_ = true;
}


//It will be called when the body context is initialized
bool Scenario_selector::initGoal1sub()
{
    return Scenario_selectorBase::initGoal1sub();
}


//It will be called when the state of the service is changed
void Scenario_selector::onGoal2subState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Scenario_selectorBase::onGoal2subState(ctx, state);
}


//It will be called when the message of the service is received
void Scenario_selector::onGoal2subEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped* event)
{
    //TODO: you need to process this message
    goal2_pose_ = std::make_shared<AC_ROS::geometry_msgs::msg::PoseStamped>();
    goal2_pose_->header = event->header;
    goal2_pose_->pose = event->pose;

    recved_goal2_ = true;
    recv_new_goal1_ = false;
    merge_state_ = MergeStateEnum::DEFAULT_VALUE;
}


//It will be called when the body context is initialized
bool Scenario_selector::initGoal2sub()
{
    return Scenario_selectorBase::initGoal2sub();
}


//It will be called when the state of the service is changed
void Scenario_selector::onGoalpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Scenario_selectorBase::onGoalpubState(ctx, state);
}


//It will be called when the body context is initialized
bool Scenario_selector::initGoalpub()
{
    auto ret = Scenario_selectorBase::initGoalpub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::geometry_msgs::msg::PoseStamped::allocate(&m_goalPubProvider);
    m_goalPubProvider.sendEvent(event);
    ACRT::geometry_msgs::msg::PoseStamped::free(event, &m_goalPubProvider);
#endif

    return ret;
}




}
}