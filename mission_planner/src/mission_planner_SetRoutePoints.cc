#include "mission_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

using namespace AC_ROS::autoware_adapi_v1_msgs::msg;
namespace planning
{
namespace mission_planner
{

//It will be called when the state of the service(autoware_adapi_v1_msgs::srv::SetRoutePointsCallee) is changed
void Mission_planner::onSetroutepointsState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Mission_plannerBase::onSetroutepointsState(ctx, state);
}


//It will be called when the caller calls this method(autoware_adapi_v1_msgs::srv::SetRoutePointsCallee)
void Mission_planner::onCallMethodSetroutepoints(const core::ContextInfo&, acfw::cm::Id callRef, const ACRT::autoware_adapi_v1_msgs::srv::SetRoutePointsParams* param)
{
    // std::cout<<" onCallMethodSetroutepoints "<<std::endl;
    //TODO: you need to process this message
    // remap --> void Mission_planner::on_set_route_points(...)

    // ACRT::autoware_adapi_v1_msgs::srv::SetRoutePointsReturn responses;
    // if (state_.state != RouteState_Constants::UNSET) {
    //     //   throw component_interface_utils::ServiceException(
    //     //     ResponseCode::ERROR_ROUTE_EXISTS, "The route is already set.");
    //     ErrorLog("The route is already set.");
    //     return;
    // }
    // if (!planner_->ready()) {
    //     //   throw component_interface_utils::ServiceException(
    //     //     ResponseCode::ERROR_PLANNER_UNREADY, "The planner is not ready.");
    //     ErrorLog("The planner is not ready.");
    //     return; 
    // }
    // if (!odometry_) {
    //     //   throw component_interface_utils::ServiceException(
    //     //     ResponseCode::ERROR_PLANNER_UNREADY, "The vehicle pose is not received.");
    //     ErrorLog("The vehicle pose is not received.");
    //     return;
    // }
    // if(!planner_->getLaneletPtr()) {
    //     ErrorLog("The lanelet_map_ptr_ is not received.");
    //     // throw component_interface_utils::ServiceException(
    //     //     ResponseCode::ERROR_PLANNER_UNREADY, "The lanelet_map_ptr_ is not received.");
    //     return;
    // }
    // //ddd add-----------------------------------------------------------------------------
    // // Use temporary pose stapmed for transform.
    // PoseStamped pose;
    // pose.header = param->SetRoutePoints_Request.header;
    // pose.pose = param->SetRoutePoints_Request.goal;

    // const auto is_in_lane = isInLane(planner_->getLaneletPtr(), odometry_->pose.pose.position);
    // bool is_goal2_in_lane = false;
    // if(goal2_ptr_ != nullptr){
    //     is_goal2_in_lane = isInLane(planner_->getLaneletPtr(), goal2_ptr_->pose.position);
    // }
    // // Convert route points.
    // DefaultPlanner::RoutePoints points;
    // if ((is_goal2_in_lane)&&(is_in_lane==false)){//按照场景，初始点设置为goal2
    //     std::cout<<"is goal2 in lane--"<<std::endl;
    //     PoseStamped pose2;
    //     pose2.header = goal2_ptr_->header;
    //     pose2.pose = goal2_ptr_->pose;
    //     points.push_back(change_goal_to_centerline(planner_->getLaneletPtr(),transform_pose(pose2).pose));
    // }
    // else{
    //     points.push_back(odometry_->pose.pose);
    // }

    // for (const auto & waypoint : param->SetRoutePoints_Request.waypoints) {
    //   pose.pose = waypoint;
    //   points.push_back(transform_pose(pose).pose);
    // }
    // pose.pose = param->SetRoutePoints_Request.goal;
    // // points.push_back(transform_pose(pose).pose);
    // points.push_back(change_goal_to_centerline(planner_->getLaneletPtr(),transform_pose(pose).pose));
    // {
    //     //publish goal1_fine 发送得到的goal1至freespace
    //     ACRT::geometry_msgs::msg::PoseStamped pose_fine;
    //     pose_fine.header = param->SetRoutePoints_Request.header;
    //     pose_fine.pose = change_goal_to_centerline(planner_->getLaneletPtr(),transform_pose(pose).pose);
    //     m_goal1FinePubProvider.sendEvent(&pose_fine);
    // }
    // //-----------------------------------------------------------------------------

    // //Plan route.
    // DefaultPlanner::LaneletRoute route = planner_->plan(points,0);
    // if (route.segments.empty()) {
    //     ErrorLog("The planned route is empty.");
    // }
    // route.header.stamp = param->SetRoutePoints_Request.header.stamp;
    // route.header.frame_id = map_frame_();
    // // Update route.
    // change_route(route);
    // change_state(RouteState_Constants::SET);
    // responses.status.success = true;
    // auto r = m_setRoutePointsCallee.reply(callRef,acfw::cm::Result::OK,&responses);
}


//It will be called when the body context is initialized
bool Mission_planner::initSetroutepoints()
{
    return Mission_plannerBase::initSetroutepoints();
}




}
}