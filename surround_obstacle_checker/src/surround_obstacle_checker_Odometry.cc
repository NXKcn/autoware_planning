#include "surround_obstacle_checker.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

namespace surround_obstacle_checker
{

//It will be called when the state of the service is changed
void Surround_obstacle_checker::onOdomSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Surround_obstacle_checkerBase::onOdomSubState(ctx, state);
}


//It will be called when the message of the service is received
void Surround_obstacle_checker::onOdomSubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry* event)
{
    odometry_ptr_ = std::make_shared<ACRT::nav_msgs::msg::Odometry>(*event);
    vehicle_stop_checker_->onOdom(odometry_ptr_);
}


//It will be called when the body context is initialized
bool Surround_obstacle_checker::initOdomSub()
{
    return Surround_obstacle_checkerBase::initOdomSub();
}




}
