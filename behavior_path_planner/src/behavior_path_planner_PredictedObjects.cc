#include "behavior_path_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace behavior_path_planner_
{

//It will be called when the state of the service is changed
void Behavior_path_planner::onPredictedobjectssubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_path_plannerBase::onPredictedobjectssubState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_path_planner::onPredictedobjectssubEvent(const core::ContextInfo&, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event)
{
    //TODO: you need to process this message
    AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects sub_msg_;
    sub_msg_.header = event->header;
    sub_msg_.objects = event->objects;
    // std::cout << " sub_msg_.objects.size() = " << (int)sub_msg_.objects.size() << std::endl;
    onPerception(&sub_msg_);
}


//It will be called when the body context is initialized
bool Behavior_path_planner::initPredictedobjectssub()
{
    return Behavior_path_plannerBase::initPredictedobjectssub();
}




}
}
