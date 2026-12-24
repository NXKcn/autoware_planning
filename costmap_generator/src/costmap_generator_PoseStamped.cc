#include "costmap_generator.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace costmap_generator
{

//It will be called when the state of the service is changed
void Costmap_generator::onGoal2subState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Costmap_generatorBase::onGoal2subState(ctx, state);
}


//It will be called when the message of the service is received
void Costmap_generator::onGoal2subEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped* event)
{
    //TODO: you need to process this message
    // std::cout << " Costmap_generator::onGoal2subEvent " << std::endl;
    std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> sub_msg = 
        std::make_shared<AC_ROS::geometry_msgs::msg::PoseStamped>();
    sub_msg->header = event->header;
    sub_msg->pose = event->pose;
    onGoal2(sub_msg);
}


//It will be called when the body context is initialized
bool Costmap_generator::initGoal2sub()
{
    return Costmap_generatorBase::initGoal2sub();
}


//It will be called when the state of the service is changed
void Costmap_generator::onGoalsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Costmap_generatorBase::onGoalsubState(ctx, state);
}


//It will be called when the message of the service is received
void Costmap_generator::onGoalsubEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped* event)
{
    //TODO: you need to process this message
    std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> sub_msg = 
        std::make_shared<AC_ROS::geometry_msgs::msg::PoseStamped>();
    sub_msg->header = event->header;
    sub_msg->pose = event->pose;
    onGoal(sub_msg);
}


//It will be called when the body context is initialized
bool Costmap_generator::initGoalsub()
{
    return Costmap_generatorBase::initGoalsub();
}

}
}