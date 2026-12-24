#include "behavior_path_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace behavior_path_planner_
{

//It will be called when the state of the service is changed
void Behavior_path_planner::onLaneletroutesubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_path_plannerBase::onLaneletroutesubState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_path_planner::onLaneletroutesubEvent(const core::ContextInfo&, const ACRT::autoware_planning_msgs::msg::LaneletRoute* event)
{
    // std::cout << " onLaneletroutesubEvent !!! " << std::endl;
    //TODO: you need to process this message
    AC_ROS::autoware_planning_msgs::msg::LaneletRoute sub_msg_;
    sub_msg_.header = event->header;
    sub_msg_.start_pose = event->start_pose;
    sub_msg_.goal_pose = event->goal_pose;
    sub_msg_.segments = event->segments;
    sub_msg_.uuid = event->uuid;
    onRoute(&sub_msg_);

    // std::cout << " start_pose.position.x = " << sub_msg_.start_pose.position.x 
    //     << " y = " << sub_msg_.start_pose.position.y 
    //     << " z = " << sub_msg_.start_pose.position.z 
    //     << std::endl;

    // std::cout << " goal_pose.position.x = " << sub_msg_.goal_pose.position.x 
    //     << " y = " << sub_msg_.goal_pose.position.y 
    //     << " z = " << sub_msg_.goal_pose.position.z 
    //     << std::endl;
}


//It will be called when the body context is initialized
bool Behavior_path_planner::initLaneletroutesub()
{
    return Behavior_path_plannerBase::initLaneletroutesub();
}




}
}
