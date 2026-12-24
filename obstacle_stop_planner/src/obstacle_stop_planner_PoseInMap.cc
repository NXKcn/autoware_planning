#include "obstacle_stop_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace motion_planning
{

//It will be called when the state of the service is changed
void Obstacle_stop_planner::onPoseInMapSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onPoseInMapSubState(ctx, state);
}


//It will be called when the message of the service is received
void Obstacle_stop_planner::onPoseInMapSubEvent(const core::ContextInfo&, const ACRT::kq_msgs::msg::PoseInMap* event)
{
    std::lock_guard<std::mutex> lock(lanelet_id_mutex_);
    current_lanelet_ids_ = event->lanelet_ids;
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initPoseInMapSub()
{
    return Obstacle_stop_plannerBase::initPoseInMapSub();
}




}