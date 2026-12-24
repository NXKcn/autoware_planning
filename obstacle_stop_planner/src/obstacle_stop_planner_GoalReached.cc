#include "obstacle_stop_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

namespace motion_planning
{

//It will be called when the state of the service is changed
void Obstacle_stop_planner::onPlanning2controlSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onPlanning2controlSubState(ctx, state);
}


//It will be called when the message of the service is received
void Obstacle_stop_planner::onPlanning2controlSubEvent(const core::ContextInfo&, const ACRT::kq_msgs::msg::GoalReached* event)
{
  // 打印接收到的消息内容
  // InfoLog("接收到消息: status=%d", event->status);
  planningStatus_ = event->status;
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initPlanning2controlSub()
{
    return Obstacle_stop_plannerBase::initPlanning2controlSub();
}




}