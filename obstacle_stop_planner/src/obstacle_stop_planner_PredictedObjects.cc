#include "obstacle_stop_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

namespace motion_planning
{

//It will be called when the state of the service is changed
void Obstacle_stop_planner::onObjectsSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onObjectsSubState(ctx, state);
}


//It will be called when the message of the service is received
void Obstacle_stop_planner::onObjectsSubEvent(const core::ContextInfo&, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event)
{
    std::lock_guard<std::mutex> lock(mutex_);

    object_ptr_ = std::make_shared<ACRT::autoware_auto_perception_msgs::msg::PredictedObjects>(*event);
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initObjectsSub()
{
    return Obstacle_stop_plannerBase::initObjectsSub();
}


//It will be called when the state of the service is changed
void Obstacle_stop_planner::onStopObjectPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onStopObjectPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initStopObjectPub()
{
    auto ret = Obstacle_stop_plannerBase::initStopObjectPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_perception_msgs::msg::PredictedObjects::allocate(m_stop_object_pubProvider.get());
    m_stop_object_pubProvider->sendEvent(event);
    ACRT::autoware_auto_perception_msgs::msg::PredictedObjects::free(event, m_stop_object_pubProvider.get());
#endif

    return ret;
}

}