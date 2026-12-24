#include "costmap_generator.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace costmap_generator
{

//It will be called when the state of the service is changed
void Costmap_generator::onOdometrysubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Costmap_generatorBase::onOdometrysubState(ctx, state);
}


//It will be called when the message of the service is received
void Costmap_generator::onOdometrysubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry* event)
{
    //TODO: you need to process this message
    std::shared_ptr<AC_ROS::nav_msgs::msg::Odometry> sub_msg = 
        std::make_shared<AC_ROS::nav_msgs::msg::Odometry>();
    sub_msg->header = event->header;
    sub_msg->child_frame_id = event->child_frame_id;
    sub_msg->pose = event->pose;
    sub_msg->twist = event->twist;
    onOdometry(sub_msg);
    
    // std::cout << " onOdometry::frame_id = " << sub_msg->header.frame_id 
    //         << " child_frame_id = " << sub_msg->child_frame_id 
    //         << " x = " << sub_msg->pose.pose.position.x 
    //         << " y = " << sub_msg->pose.pose.position.y
    //         << std::endl;

    // std::stringstream ss;
    // ss << std::fixed;
    // ss << " orx " << std::setprecision(6) << sub_msg->pose.pose.orientation.x
    //    << " ory " << std::setprecision(6) << sub_msg->pose.pose.orientation.y
    //    << " orz " << std::setprecision(6) << sub_msg->pose.pose.orientation.z
    //    << " orw " << std::setprecision(6) << sub_msg->pose.pose.orientation.w;
    // std::cout << ss.str() << std::endl;

}


//It will be called when the body context is initialized
bool Costmap_generator::initOdometrysub()
{
    return Costmap_generatorBase::initOdometrysub();
}




}
}