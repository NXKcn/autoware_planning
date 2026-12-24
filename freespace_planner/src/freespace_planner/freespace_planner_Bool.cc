#include "freespace_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Freespace_planner::onParkingStatePubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onParkingStatePubState(ctx, state);
}


//It will be called when the body context is initialized
bool Freespace_planner::initParkingStatePub()
{
    auto ret = Freespace_plannerBase::initParkingStatePub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::std_msgs::msg::Bool::allocate(&m_parking_state_pub_Provider);
    m_parking_state_pub_Provider.sendEvent(event);
    ACRT::std_msgs::msg::Bool::free(event, &m_parking_state_pub_Provider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Freespace_planner::onSubIsInLaneState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onSubIsInLaneState(ctx, state);
}


//It will be called when the message of the service is received
void Freespace_planner::onSubIsInLaneEvent(const core::ContextInfo&, const ACRT::std_msgs::msg::Bool* event)
{
    //TODO: you need to process this message
    // std::cout << "onSubIsInLaneEvent" << std::endl;
    is_in_lane_ = std::make_shared<Bool>();
    is_in_lane_->data = event->data;
}


//It will be called when the body context is initialized
bool Freespace_planner::initSubIsInLane()
{
    return Freespace_plannerBase::initSubIsInLane();
}


//It will be called when the state of the service is changed
void Freespace_planner::onPlanningStatePubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onPlanningStatePubState(ctx, state);
}


//It will be called when the body context is initialized
bool Freespace_planner::initPlanningStatePub()
{
    auto ret = Freespace_plannerBase::initPlanningStatePub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::std_msgs::msg::Bool::allocate(&m_planning_state_pub_Provider);
    m_planning_state_pub_Provider.sendEvent(event);
    ACRT::std_msgs::msg::Bool::free(event, &m_planning_state_pub_Provider);
#endif

    return ret;
}




}
}