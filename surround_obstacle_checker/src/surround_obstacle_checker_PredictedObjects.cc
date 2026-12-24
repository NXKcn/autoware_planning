#include "surround_obstacle_checker.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

namespace surround_obstacle_checker
{

//It will be called when the state of the service is changed
void Surround_obstacle_checker::onObjectsSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Surround_obstacle_checkerBase::onObjectsSubState(ctx, state);
}


//It will be called when the message of the service is received
void Surround_obstacle_checker::onObjectsSubEvent(const core::ContextInfo&, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event)
{
    object_ptr_ = std::make_shared<ACRT::autoware_auto_perception_msgs::msg::PredictedObjects>(*event);
}


//It will be called when the body context is initialized
bool Surround_obstacle_checker::initObjectsSub()
{
    return Surround_obstacle_checkerBase::initObjectsSub();
}




}