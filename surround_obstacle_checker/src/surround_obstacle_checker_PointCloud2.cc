#include "surround_obstacle_checker.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

namespace surround_obstacle_checker
{

//It will be called when the state of the service is changed
void Surround_obstacle_checker::onPointcloudSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Surround_obstacle_checkerBase::onPointcloudSubState(ctx, state);
}


//It will be called when the message of the service is received
void Surround_obstacle_checker::onPointcloudSubEvent(const core::ContextInfo&, const ACRT::sensor_msgs::msg::PointCloud2* event)
{
    pointcloud_ptr_ = std::make_shared<ACRT::sensor_msgs::msg::PointCloud2>(*event);
}


//It will be called when the body context is initialized
bool Surround_obstacle_checker::initPointcloudSub()
{
    return Surround_obstacle_checkerBase::initPointcloudSub();
}




}