#include "obstacle_avoidance_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Obstacle_avoidance_planner::onObjectsSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_avoidance_plannerBase::onObjectsSubState(ctx, state);
}


//It will be called when the message of the service is received
void Obstacle_avoidance_planner::onObjectsSubEvent(const core::ContextInfo&, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event)
{
    //TODO: you need to process this message
    PredictedObjects predicted_objects;
    predicted_objects.header = event->header;
    predicted_objects.objects = event->objects;
    objects_ptr_ = std::make_unique<PredictedObjects>(predicted_objects);
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_planner::initObjectsSub()
{
    return Obstacle_avoidance_plannerBase::initObjectsSub();
}




}
}