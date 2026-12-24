#include "obstacle_stop_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace motion_planning
{

//It will be called when the state of the service is changed
void Obstacle_stop_planner::onMaxVelocitySubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onMaxVelocitySubState(ctx, state);
}


//It will be called when the message of the service is received
void Obstacle_stop_planner::onMaxVelocitySubEvent(const core::ContextInfo&, const ACRT::tier4_planning_msgs::msg::VelocityLimit* event)
{
    // std::cout<<" @@@@@@ in stop receive external_velocity_limit_ "<<external_velocity_limit_<<std::endl;
    external_velocity_limit_ = event->max_velocity;
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initMaxVelocitySub()
{
    return Obstacle_stop_plannerBase::initMaxVelocitySub();
}


//It will be called when the state of the service is changed
void Obstacle_stop_planner::onMaxVelocityCandidatesPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onMaxVelocityCandidatesPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initMaxVelocityCandidatesPub()
{
    auto ret = Obstacle_stop_plannerBase::initMaxVelocityCandidatesPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::tier4_planning_msgs::msg::VelocityLimit::allocate(m_max_velocity_candidates_pubProvider.get());
    m_max_velocity_candidates_pubProvider->sendEvent(event);
    ACRT::tier4_planning_msgs::msg::VelocityLimit::free(event, m_max_velocity_candidates_pubProvider.get());
#endif

    return ret;
}




}