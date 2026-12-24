#include "behavior_velocity_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Behavior_velocity_planner::onSubPredictedObjectsState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_velocity_plannerBase::onSubPredictedObjectsState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_velocity_planner::onSubPredictedObjectsEvent(const core::ContextInfo&, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event)
{
    //TODO: you need to process this message

    std::lock_guard<std::mutex> lock(mutex_);
    planner_data_.predicted_objects->header = event->header;
    planner_data_.predicted_objects->objects = event->objects;
}


//It will be called when the body context is initialized
bool Behavior_velocity_planner::initSubPredictedObjects()
{
    return Behavior_velocity_plannerBase::initSubPredictedObjects();
}




}
}