#include "behavior_path_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace behavior_path_planner_
{

//It will be called when the state of the service is changed
void Behavior_path_planner::onOdometrysubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_path_plannerBase::onOdometrysubState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_path_planner::onOdometrysubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry* event)
{
    // std::cout << " onOdometrysubEvent !!! " << std::endl;
    //TODO: you need to process this message
    AC_ROS::nav_msgs::msg::Odometry sub_msg_;
    sub_msg_.header = event->header;
    sub_msg_.child_frame_id = event->child_frame_id;
    sub_msg_.pose = event->pose;
    sub_msg_.twist = event->twist;
    onVelocity(&sub_msg_);

    AC_ROS::geometry_msgs::msg::PoseStamped sub_msg_2_;
    sub_msg_2_.header = event->header;
    sub_msg_2_.pose = event->pose.pose;
    onPoseStamped(&sub_msg_2_);

    // std::cout << " pose.position.x = " << sub_msg_2_.pose.position.x 
    //         << " y = " << sub_msg_2_.pose.position.y 
    //         << " z = " << sub_msg_2_.pose.position.z 
    //         << std::endl;
}


//It will be called when the body context is initialized
bool Behavior_path_planner::initOdometrysub()
{
    return Behavior_path_plannerBase::initOdometrysub();
}




}
}
