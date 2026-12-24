#include "obstacle_stop_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace motion_planning
{

//It will be called when the state of the service is changed
void Obstacle_stop_planner::onDroppingBucketStateSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onDroppingBucketStateSubState(ctx, state);
}


//It will be called when the message of the service is received
void Obstacle_stop_planner::onDroppingBucketStateSubEvent(const core::ContextInfo&, const ACRT::std_msgs::msg::UInt8* event)
{
    // 打印接收到的消息内容
    // InfoLog("接收到消息: data=%d", event->data);
    controlData_ = event->data;
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initDroppingBucketStateSub()
{
    return Obstacle_stop_plannerBase::initDroppingBucketStateSub();
}




}