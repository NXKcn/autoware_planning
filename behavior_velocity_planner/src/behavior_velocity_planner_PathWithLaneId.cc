#include "behavior_velocity_planner.h"
#include "lanelet2_extension/utility/message_conversion.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

namespace wch_design
{
namespace planning
{
namespace
{
AC_ROS::geometry_msgs::msg::PoseStamped transform2pose(
  const AC_ROS::geometry_msgs::msg::TransformStamped & transform)
{
  AC_ROS::geometry_msgs::msg::PoseStamped pose;
  pose.header = transform.header;
  pose.pose.position.x = transform.transform.translation.x;
  pose.pose.position.y = transform.transform.translation.y;
  pose.pose.position.z = transform.transform.translation.z;
  pose.pose.orientation = transform.transform.rotation;
  return pose;
}

std::vector<AC_ROS::geometry_msgs::msg::Point> get_path_bound(
  const lanelet::CompoundLineString3d & lanelet_bound,
  const lanelet::CompoundLineString2d & lanelet_centerline, const double s_start,
  const double s_end)
{
  const auto lanelet_bound_2d = lanelet::utils::to2D(lanelet_bound);
  const auto s_bound_start =
    lanelet::geometry::toArcCoordinates(
      lanelet_bound_2d, lanelet::geometry::interpolatedPointAtDistance(lanelet_centerline, s_start))
    .length;
  const auto s_bound_end =
    lanelet::geometry::toArcCoordinates(
      lanelet_bound_2d, lanelet::geometry::interpolatedPointAtDistance(lanelet_centerline, s_end))
    .length;

  std::vector<AC_ROS::geometry_msgs::msg::Point> path_bound{};
  auto s = 0.;

  for (auto it = lanelet_bound.begin(); it != std::prev(lanelet_bound.end()); ++it) {
    s += lanelet::geometry::distance2d(*it, *std::next(it));
    if (s < s_bound_start) {
      continue;
    }

    if (path_bound.empty()) {
      const auto interpolated_point =
        lanelet::geometry::interpolatedPointAtDistance(lanelet_bound, s_bound_start);
      path_bound.push_back(lanelet::utils::conversion::toGeomMsgPt(interpolated_point));
    } else {
      path_bound.push_back(lanelet::utils::conversion::toGeomMsgPt(*it));
    }

    if (s >= s_bound_end) {
      const auto interpolated_point =
        lanelet::geometry::interpolatedPointAtDistance(lanelet_bound, s_bound_end);
      path_bound.push_back(lanelet::utils::conversion::toGeomMsgPt(interpolated_point));
      break;
    }
  }

  return path_bound;
}

lanelet::ConstLanelets calcLaneAroundPose(
  const std::shared_ptr<route_handler::RouteHandler> route_handler, const AC_ROS::geometry_msgs::msg::Pose & pose, const double forward_length,
  const double backward_length)
{
  lanelet::ConstLanelet current_lane;
  if (!route_handler->getClosestLaneletWithinRoute(pose, &current_lane)) {
    ErrorLog("[behavior_velocity_planner_PathWithLaneId]: failed to find closest lanelet within route!!!");
    return {};  // TODO(Horibe)
  }

  // For current_lanes with desired length
  lanelet::ConstLanelets current_lanes =
    route_handler->getLaneletSequence(current_lane, pose, backward_length, forward_length);

  return current_lanes;
}
}  // namespace

//It will be called when the state of the service is changed
void Behavior_velocity_planner::onSubPathWithLaneIdState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_velocity_plannerBase::onSubPathWithLaneIdState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_velocity_planner::onSubPathWithLaneIdEvent(const core::ContextInfo&, const ACRT::autoware_auto_planning_msgs::msg::PathWithLaneId* event)
{
    //TODO: you need to process this message
    std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId> input_path_msg {std::make_shared<AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId>()};
    input_path_msg->header = event->header;
    input_path_msg->points = event->points;
    input_path_msg->drivable_area = event->drivable_area;

    mutex_.lock();  // for planner_data_

    // Check ready
    tf2_listener_->setBufferLength(100);
    auto transform_optional = tf2_listener_->getTransformFromBaselinkToGlobal();
    if (!transform_optional) {
      // if no transform found, return
      InfoLog("waiting for transform from `map` to `base_link`");
      mutex_.unlock();
      return;
    }
    planner_data_.current_pose = transform2pose(*transform_optional);

    if (!isDataReady(planner_data_)) {
      mutex_.unlock();
      return;
    }

    // NOTE: planner_data must not be referenced for multithreading
    const auto planner_data = planner_data_;
    mutex_.unlock();

    if (input_path_msg->points.empty()) {
      return;
    }

    const AC_ROS::autoware_auto_planning_msgs::msg::Path output_path_msg =
      generatePath(input_path_msg, planner_data);
    
    if(planner_data.comfortable_stop_enabled == true){
      InfoLogThrottle(5000, "planner_data.comfortable_stop_enabled = true");
    }else{
      // InfoLogThrottle(5000, "planner_data.comfortable_stop_enabled = false");
    }
    
    // ==========================================================================================================================
    // @ why 这里增加左右边距的代码
    // warn !!! 这里的route_handler_ 和 path planner 的不一致！！
    // const auto current_lanes_with_backward_margin =
    // util::calcLaneAroundPose(planner_data_.route_handler_.planner_data_.current_pose.pose, planner_data_->parameters.forward_path_length, planner_data_->parameters.backward_path_length);
    const auto current_lanes_with_backward_margin =
        calcLaneAroundPose(planner_data_.route_handler_,planner_data_.current_pose.pose, 200.0, 5.0);
    
    const lanelet::LaneletSequence extended_lanelet_sequence(current_lanes_with_backward_margin);

    // auto s_start = planner_data_->parameters.backward_path_length;
    // auto s_end = planner_data_->parameters.forward_path_length;
    auto s_start = 5.0;
    auto s_end = 200.0;

    // const auto s_bound_start = s_start - planner_data_->parameters.vehicle_info.max_longitudinal_offset_m;
    // const auto s_bound_end = s_end + planner_data_->parameters.vehicle_info.max_longitudinal_offset_m;


    const auto s_bound_start = s_start - 7.43;
    const auto s_bound_end = s_end + 7.43;


    auto s_offset = 0.0;

    auto humble_output_path_event = ACRT::autoware_planning_msgs::msg::Path::allocate(m_humble_path_pubProvider.get());
    humble_output_path_event->header.frame_id = "map";
    // humble_output_path_msg.header.stamp = this->now();
    humble_output_path_event->header.stamp = migration_utils::getTimeStampNow();

    for (const auto & path_point : output_path_msg.points) {

        // 这里需遍历point进行拷贝
        AC_ROS::autoware_planning_msgs::msg::PathPoint point;
        point.pose = path_point.pose;
        point.longitudinal_velocity_mps = path_point.longitudinal_velocity_mps;
        point.lateral_velocity_mps = path_point.lateral_velocity_mps;
        point.heading_rate_rps = path_point.heading_rate_rps;
        point.is_final = path_point.is_final;


        humble_output_path_event->points.push_back(point);
    }

    const auto s_bound_start_offset = std::max(0., s_offset + s_bound_start);
    const auto s_bound_end_offset = std::max(0., s_offset + s_bound_end);
    humble_output_path_event->left_bound = get_path_bound(
        extended_lanelet_sequence.leftBound(), extended_lanelet_sequence.centerline2d(),
        s_bound_start_offset, s_bound_end_offset);
    humble_output_path_event->right_bound = get_path_bound(
        extended_lanelet_sequence.rightBound(), extended_lanelet_sequence.centerline2d(),
        s_bound_start_offset, s_bound_end_offset);

    // humble_path_pub_->publish(humble_output_path_msg);
    m_humble_path_pubProvider->sendEvent(humble_output_path_event);
    ACRT::autoware_planning_msgs::msg::Path::free(humble_output_path_event, m_humble_path_pubProvider.get());

    // ==========================================================================================================================
    
    // path_pub_->publish(output_path_msg);
    this->publishPathMsg(output_path_msg);
    
    // stop_reason_diag_pub_->publish(planner_manager_.getStopReasonDiag());
    this->publishStopReasonDiagMsg(planner_manager_.getStopReasonDiag());

    // if (debug_viz_pub_->get_subscription_count() > 0) {
    //   publishDebugMarker(output_path_msg);
    // }
    if (m_debug_viz_pubProvider->getSubCount() > 0) {
      publishDebugMarker(output_path_msg);
    }
}


//It will be called when the body context is initialized
bool Behavior_velocity_planner::initSubPathWithLaneId()
{
    return Behavior_velocity_plannerBase::initSubPathWithLaneId();
}


}
}