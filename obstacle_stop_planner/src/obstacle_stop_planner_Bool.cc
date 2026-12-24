#include "obstacle_stop_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

namespace motion_planning
{

//It will be called when the state of the service is changed
void Obstacle_stop_planner::onIsArrivedFixedpointarrivedPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onIsArrivedFixedpointarrivedPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initIsArrivedFixedpointarrivedPub()
{
    auto ret = Obstacle_stop_plannerBase::initIsArrivedFixedpointarrivedPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::std_msgs::msg::Bool::allocate(m_is_arrived_fixedpointarrived_pubProvider.get());
    m_is_arrived_fixedpointarrived_pubProvider->sendEvent(event);
    ACRT::std_msgs::msg::Bool::free(event, m_is_arrived_fixedpointarrived_pubProvider.get());
#endif

    return ret;
}

//It will be called when the state of the service is changed
void Obstacle_stop_planner::onPlanningStateSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onPlanningStateSubState(ctx, state);
}


//It will be called when the message of the service is received
void Obstacle_stop_planner::onPlanningStateSubEvent(const core::ContextInfo&, const ACRT::std_msgs::msg::Bool* event)
{
    // planning_state_ = event->data;
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initPlanningStateSub()
{
    return Obstacle_stop_plannerBase::initPlanningStateSub();
}



}
