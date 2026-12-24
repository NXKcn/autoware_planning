#include "mission_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

using namespace AC_ROS::autoware_adapi_v1_msgs::msg;

namespace planning
{
using AC_ROS::autoware_planning_msgs::msg::LaneletPrimitive;
using AC_ROS::autoware_planning_msgs::msg::LaneletSegment;

LaneletPrimitive convert(const LaneletPrimitive & p)
{
    LaneletPrimitive primitive;
    primitive.id = p.id;
    primitive.primitive_type = p.primitive_type;
    return primitive;
}

LaneletSegment convert(const LaneletSegment & s)
{
    LaneletSegment segment;
    LaneletPrimitive primitive;
    segment.preferred_primitive.id = s.preferred_primitive.id;
    segment.primitives.push_back(convert(s.preferred_primitive));
    for (const auto & p : s.primitives) {
    segment.primitives.push_back(convert(p));
    }
    return segment;
}

namespace mission_planner
{
//It will be called when the state of the service(autoware_planning_msgs::srv::SetRouteCallee) is changed
void Mission_planner::onSetrouteState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Mission_plannerBase::onSetrouteState(ctx, state);
}


//It will be called when the caller calls this method(autoware_planning_msgs::srv::SetRouteCallee)
void Mission_planner::onCallMethodSetroute(const core::ContextInfo&, acfw::cm::Id callRef, const ACRT::autoware_planning_msgs::srv::SetRouteParams* param)
{
    //TODO: you need to process this message
    // remap --> void Mission_planner::on_set_route(...)
    // using ResponseCode = autoware_adapi_v1_msgs::srv::SetRoute::Response; 
    
    // ACRT::autoware_planning_msgs::srv::SetRouteReturn responses;
    
    // if (state_.state != RouteState_Constants::UNSET) {
    //     // throw component_interface_utils::ServiceException(
    //     // ResponseCode::ERROR_ROUTE_EXISTS, "The route is already set.");
    //     ErrorLog("The route is already set.");
    // }
    // if (!odometry_) {
    //     // throw component_interface_utils::ServiceException(
    //     // ResponseCode::ERROR_PLANNER_UNREADY, "The vehicle pose is not received.");
    //     ErrorLog("The vehicle pose is not received.");
    // }
    
    // // Use temporary pose stapmed for transform.
    // PoseStamped pose;
    // pose.header = param->SetRoute_Request.header;
    // pose.pose = param->SetRoute_Request.goal;
    
    // // Convert route.
    // LaneletRoute route;
    // route.header.stamp = param->SetRoute_Request.header.stamp;
    // route.header.frame_id = map_frame_();
    // route.start_pose = odometry_->pose.pose;
    // route.goal_pose = transform_pose(pose).pose;
    // for (const auto & segment : param->SetRoute_Request.segments) {
    //     route.segments.push_back(planning::convert(segment));
    // }
    
    // // Update route.
    // change_route(route);
    // change_state(RouteState_Constants::SET);
    // responses.status.success = true;
    // auto r = m_setRouteCallee.reply(callRef,acfw::cm::Result::OK,&responses);
    
}


//It will be called when the body context is initialized
bool Mission_planner::initSetroute()
{
    return Mission_plannerBase::initSetroute();
}




}
}