#include "elastic_band_smoother.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Elastic_band_smoother::onOdometrySubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Elastic_band_smootherBase::onOdometrySubState(ctx, state);
}


//It will be called when the message of the service is received
void Elastic_band_smoother::onOdometrySubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry* event)
{
    //TODO: you need to process this message
    // std::cout << "onOdometrySubEvent" << std::endl;
    ego_state_ptr = std::make_shared<AC_ROS::nav_msgs::msg::Odometry>();
    ego_state_ptr->header = event->header;
    ego_state_ptr->child_frame_id = event->child_frame_id;
    ego_state_ptr->pose = event->pose;
    ego_state_ptr->twist = event->twist;
}


//It will be called when the body context is initialized
bool Elastic_band_smoother::initOdometrySub()
{
    return Elastic_band_smootherBase::initOdometrySub();
}




}
}