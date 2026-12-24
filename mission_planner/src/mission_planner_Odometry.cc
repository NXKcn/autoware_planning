#include "mission_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

using namespace AC_ROS::autoware_adapi_v1_msgs::msg;

namespace planning
{
namespace mission_planner
{

//It will be called when the state of the service is changed
void Mission_planner::onOdometrysubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Mission_plannerBase::onOdometrysubState(ctx, state);
}


//It will be called when the message of the service is received
void Mission_planner::onOdometrysubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry* event)
{
    //TODO: you need to process this message
    std::shared_ptr<Odometry> odometry_t_ = std::make_shared<Odometry>();
    odometry_t_->header = event->header;
    odometry_t_->child_frame_id = event->child_frame_id;
    odometry_t_->pose = event->pose;
    odometry_t_->twist = event->twist;

    odometry_ = odometry_t_;
    // NOTE: Do not check in the changing state as goal may change.
    if (state_.state == RouteState_Constants::SET) {
      PoseStamped pose;
      pose.header = odometry_->header;
      pose.pose = odometry_->pose.pose;
      if (!current_scenario_trajectory_ || current_scenario_trajectory_->points.empty()) {
        WarnLogThrottle(1000,"current_scenario_trajectory_ is null or empty, skipping.");
        return;
      }

      const auto is_driving_forward_opt =
        motion_utils::isDrivingForwardWithTwist(current_scenario_trajectory_->points);
      if (!is_driving_forward_opt.has_value()) {
        WarnLogThrottle(1000,
          "Failed to determine driving direction (optional has no value),Manually set driving direction to FORWARD (true).");
      }
      const bool is_driving_forward =
        is_driving_forward_opt.has_value() ? is_driving_forward_opt.value() : true;
      // const bool is_driving_forward = is_driving_forward_opt.value();
      std::vector<double> arrival_params =
        is_driving_forward ? forward_arrival_params : backward_arrival_params;

      AC_ROS::geometry_msgs::msg::PoseStamped goal;
      auto goal_pose_from_checker = arrival_checker_.get_goal_pose();
      if (goal_pose_from_checker) {
        goal = *goal_pose_from_checker;
      } else {
        WarnLogThrottle(1000, "goal_pose is null");
        return;
      }

      if (arrival_checker_.is_arrived(
            pose,
            calcDistance_(
              *current_scenario_trajectory_, odometry_, goal, arrival_params, is_driving_forward))) {
        std::cout << "arrived" << std::endl;
        change_state(RouteState_Constants::ARRIVED);
      }
    }
    // std::cout << "is_driving_forward: " << is_driving_forward << std::endl;
    // std::cout << "forward_arrival_params[0]: " << forward_arrival_params[0]
    //           << "forward_arrival_params[1]: " << forward_arrival_params[1] << std::endl;
    // std::cout << "backward_arrival_params[0]: " << backward_arrival_params[0] 
    //           << "backward_arrival_params[1]: " << backward_arrival_params[1] << std::endl;
}


//It will be called when the body context is initialized
bool Mission_planner::initOdometrysub()
{
    return Mission_plannerBase::initOdometrysub();
}




}
}